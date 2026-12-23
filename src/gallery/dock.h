// dock.h - the window layout: a tree of splits whose leaves hold tabs.
//
//   Split(horizontal, 0.22)
//    |- Leaf [Files]
//    `- Split(vertical, 0.5)
//        |- Leaf [Ideas.md] [Todo.md]
//        `- Leaf [Journal.md]
//
// Any view (an open note, the file list) is a "panel" living in one leaf. Tabs can be dragged
// between leaves, or dropped on a leaf's edge to split it (like Obsidian's panes). Pure logic here;
// drawing and dragging are in panes_dock.cpp. The layout is saved as JSON and restored on start.

#ifndef NOTES_NOTES_DOCK_H
#define NOTES_NOTES_DOCK_H

#include <algorithm>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace nt::notes {

enum class PanelKind { Note, Files };
enum class Side { Center, Left, Right, Top, Bottom };

struct Panel {
    int id = 0;
    PanelKind kind = PanelKind::Files;
    std::string path;  // Note: path of the .md file relative to the vault
};

struct DockNode {
    int id = 0;
    bool leaf = true;
    // split
    bool horizontal = true;  // children side by side (a | b); false = stacked (a over b)
    float ratio = 0.5f;      // share of the first child
    std::unique_ptr<DockNode> a, b;
    // leaf
    std::vector<int> tabs;   // panel ids
    int active = -1;         // panel id
    // computed each frame by the drawing code
    float x = 0, y = 0, w = 0, h = 0;
};

class Dock {
public:
    Dock() { ResetDefault(); }

    void ResetDefault() {
        panels_.clear();
        next_panel_ = 1;
        next_node_ = 1;
        root_ = NewLeaf();
        focus_ = root_.get();
    }

    DockNode* root() { return root_.get(); }
    DockNode* focused() { return Valid(focus_) ? focus_ : (focus_ = FirstLeaf(root_.get())); }
    void Focus(DockNode* leaf) { if (leaf && leaf->leaf) focus_ = leaf; }

    Panel* Find(int id) {
        auto it = panels_.find(id);
        return it == panels_.end() ? nullptr : &it->second;
    }
    int FindPanel(PanelKind kind, const std::string& path = "") const {
        for (const auto& [id, p] : panels_) if (p.kind == kind && (kind != PanelKind::Note || p.path == path)) return id;
        return 0;
    }
    DockNode* LeafOf(int panel_id) { return LeafOfIn(root_.get(), panel_id); }
    size_t PanelCount() const { return panels_.size(); }

    // Opens a panel (or just focuses it if it is already open somewhere).
    int Open(PanelKind kind, const std::string& path = "", DockNode* into = nullptr) {
        int existing = FindPanel(kind, path);
        if (existing) {
            if (DockNode* l = LeafOf(existing)) { l->active = existing; focus_ = l; }
            return existing;
        }
        DockNode* leaf = into && Valid(into) ? into : focused();
        Panel p; p.id = next_panel_++; p.kind = kind; p.path = path;
        panels_[p.id] = p;
        leaf->tabs.push_back(p.id);
        leaf->active = p.id;
        focus_ = leaf;
        return p.id;
    }

    void Close(int panel_id) {
        DockNode* leaf = LeafOf(panel_id);
        if (leaf) RemoveTab(leaf, panel_id);
        panels_.erase(panel_id);
        if (leaf) Collapse(leaf);
    }

    void ClosePath(const std::string& path) {
        int id = FindPanel(PanelKind::Note, path);
        if (id) Close(id);
    }
    // A note was renamed or moved.
    void RenamePath(const std::string& from, const std::string& to) {
        for (auto& [id, p] : panels_) if (p.kind == PanelKind::Note && p.path == from) p.path = to;
    }

    // Splits `leaf` and returns the new, empty leaf (on the requested side).
    DockNode* Split(DockNode* leaf, Side side) {
        if (!leaf || !leaf->leaf || side == Side::Center) return nullptr;
        std::unique_ptr<DockNode>* slot = SlotOf(leaf);
        if (!slot) return nullptr;
        auto split = std::make_unique<DockNode>();
        split->id = next_node_++;
        split->leaf = false;
        split->horizontal = side == Side::Left || side == Side::Right;
        split->ratio = 0.5f;
        auto fresh = NewLeaf();
        DockNode* fresh_ptr = fresh.get();
        std::unique_ptr<DockNode> old = std::move(*slot);
        if (side == Side::Left || side == Side::Top) { split->a = std::move(fresh); split->b = std::move(old); }
        else { split->a = std::move(old); split->b = std::move(fresh); }
        *slot = std::move(split);
        return fresh_ptr;
    }

    // Drops a panel onto a leaf: as a tab (Center, at `index`) or into a new split on an edge.
    void Move(int panel_id, DockNode* dst, Side side, int index = -1) {
        DockNode* src = LeafOf(panel_id);
        if (!src || !dst || !dst->leaf) return;
        if (side == Side::Center) {
            if (src == dst) {  // reorder within the strip
                auto it = std::find(dst->tabs.begin(), dst->tabs.end(), panel_id);
                int from = static_cast<int>(it - dst->tabs.begin());
                dst->tabs.erase(it);
                int to = index < 0 ? static_cast<int>(dst->tabs.size()) : std::min(index > from ? index - 1 : index, static_cast<int>(dst->tabs.size()));
                dst->tabs.insert(dst->tabs.begin() + to, panel_id);
                dst->active = panel_id;
                return;
            }
            int at = index < 0 ? static_cast<int>(dst->tabs.size()) : std::min(index, static_cast<int>(dst->tabs.size()));
            dst->tabs.insert(dst->tabs.begin() + at, panel_id);
            dst->active = panel_id;
            RemoveTab(src, panel_id);
            focus_ = dst;
            Collapse(src);
            return;
        }
        if (src == dst && dst->tabs.size() == 1) return;  // nothing to split off
        DockNode* fresh = Split(dst, side);
        if (!fresh) return;
        fresh->tabs.push_back(panel_id);
        fresh->active = panel_id;
        RemoveTab(src, panel_id);
        focus_ = fresh;
        Collapse(src);
    }

    // ---- persistence ----
    nlohmann::json Save() const {
        nlohmann::json j;
        j["root"] = SaveNode(root_.get());
        j["version"] = 1;
        return j;
    }
    bool Load(const nlohmann::json& j) {
        if (!j.is_object() || !j.contains("root")) return false;
        panels_.clear();
        next_panel_ = next_node_ = 1;
        auto n = LoadNode(j["root"], 0);
        if (!n) { ResetDefault(); return false; }
        root_ = std::move(n);
        focus_ = FirstLeaf(root_.get());
        return true;
    }

    void ForEachLeaf(const std::function<void(DockNode&)>& fn) { Each(root_.get(), fn); }
    void ForEachPanel(const std::function<void(Panel&)>& fn) { for (auto& [id, p] : panels_) fn(p); }

private:
    std::unique_ptr<DockNode> NewLeaf() {
        auto n = std::make_unique<DockNode>();
        n->id = next_node_++;
        return n;
    }
    static void Each(DockNode* n, const std::function<void(DockNode&)>& fn) {
        if (!n) return;
        if (n->leaf) { fn(*n); return; }
        Each(n->a.get(), fn);
        Each(n->b.get(), fn);
    }
    static DockNode* FirstLeaf(DockNode* n) {
        while (n && !n->leaf) n = n->a.get();
        return n;
    }
    bool Valid(DockNode* n) { bool ok = false; Each(root_.get(), [&](DockNode& l) { if (&l == n) ok = true; }); return ok; }
    static DockNode* LeafOfIn(DockNode* n, int panel_id) {
        if (!n) return nullptr;
        if (n->leaf) return std::find(n->tabs.begin(), n->tabs.end(), panel_id) != n->tabs.end() ? n : nullptr;
        if (DockNode* r = LeafOfIn(n->a.get(), panel_id)) return r;
        return LeafOfIn(n->b.get(), panel_id);
    }
    std::unique_ptr<DockNode>* SlotIn(std::unique_ptr<DockNode>* slot, DockNode* target) {
        if (!*slot) return nullptr;
        if (slot->get() == target) return slot;
        if ((*slot)->leaf) return nullptr;
        if (auto* r = SlotIn(&(*slot)->a, target)) return r;
        return SlotIn(&(*slot)->b, target);
    }
    std::unique_ptr<DockNode>* SlotOf(DockNode* n) { return SlotIn(&root_, n); }

    void RemoveTab(DockNode* leaf, int panel_id) {
        auto it = std::find(leaf->tabs.begin(), leaf->tabs.end(), panel_id);
        if (it == leaf->tabs.end()) return;
        size_t pos = static_cast<size_t>(it - leaf->tabs.begin());
        leaf->tabs.erase(it);
        if (leaf->active == panel_id) leaf->active = leaf->tabs.empty() ? -1 : leaf->tabs[std::min(pos, leaf->tabs.size() - 1)];
    }

    // An empty leaf that has a sibling disappears and the sibling takes its parent's place.
    void Collapse(DockNode* leaf) {
        if (!leaf->tabs.empty() || leaf == root_.get()) return;
        std::function<bool(std::unique_ptr<DockNode>*)> go = [&](std::unique_ptr<DockNode>* slot) -> bool {
            DockNode* n = slot->get();
            if (!n || n->leaf) return false;
            std::unique_ptr<DockNode>* kid = nullptr;
            std::unique_ptr<DockNode>* other = nullptr;
            if (n->a.get() == leaf) { kid = &n->a; other = &n->b; }
            else if (n->b.get() == leaf) { kid = &n->b; other = &n->a; }
            if (kid) {
                std::unique_ptr<DockNode> keep = std::move(*other);
                bool had_focus = focus_ == leaf;
                *slot = std::move(keep);
                if (had_focus || !Valid(focus_)) focus_ = FirstLeaf(slot->get());
                return true;
            }
            return go(&n->a) || go(&n->b);
        };
        go(&root_);
    }

    nlohmann::json SaveNode(const DockNode* n) const {
        nlohmann::json j;
        if (n->leaf) {
            j["leaf"] = true;
            j["tabs"] = nlohmann::json::array();
            int active_idx = 0, i = 0;
            for (int id : n->tabs) {
                auto it = panels_.find(id);
                if (it == panels_.end()) continue;
                j["tabs"].push_back({{"k", it->second.kind == PanelKind::Note ? "note" : "files"}, {"p", it->second.path}});
                if (id == n->active) active_idx = i;
                ++i;
            }
            j["active"] = active_idx;
        } else {
            j["leaf"] = false;
            j["h"] = n->horizontal;
            j["r"] = n->ratio;
            j["a"] = SaveNode(n->a.get());
            j["b"] = SaveNode(n->b.get());
        }
        return j;
    }
    std::unique_ptr<DockNode> LoadNode(const nlohmann::json& j, int depth) {
        if (!j.is_object() || depth > 12) return nullptr;
        auto n = std::make_unique<DockNode>();
        n->id = next_node_++;
        if (j.value("leaf", true)) {
            int active_idx = j.value("active", 0), i = 0;
            if (j.contains("tabs") && j["tabs"].is_array()) {
                for (const auto& t : j["tabs"]) {
                    std::string k = t.value("k", "");
                    Panel p; p.id = next_panel_++;
                    p.kind = k == "note" ? PanelKind::Note : PanelKind::Files;
                    p.path = t.value("p", std::string());
                    if (p.kind == PanelKind::Note && p.path.empty()) continue;
                    if (p.kind != PanelKind::Note) {
                        bool dup = false;  // one file list at most
                        for (auto& [id, q] : panels_) if (q.kind == p.kind) dup = true;
                        if (dup) continue;
                    }
                    panels_[p.id] = p;
                    n->tabs.push_back(p.id);
                    if (i == active_idx) n->active = p.id;
                    ++i;
                }
            }
            if (n->active < 0 && !n->tabs.empty()) n->active = n->tabs[0];
            return n;
        }
        n->leaf = false;
        n->horizontal = j.value("h", true);
        n->ratio = std::clamp(j.value("r", 0.5f), 0.1f, 0.9f);
        n->a = LoadNode(j.value("a", nlohmann::json()), depth + 1);
        n->b = LoadNode(j.value("b", nlohmann::json()), depth + 1);
        if (!n->a || !n->b) return nullptr;
        return n;
    }

    std::unique_ptr<DockNode> root_;
    DockNode* focus_ = nullptr;
    std::map<int, Panel> panels_;
    int next_panel_ = 1, next_node_ = 1;
};

}  // namespace nt::notes

#endif  // NOTES_NOTES_DOCK_H
