// studio/layout.h - Blender-style area layout: a binary tree of splits whose leaves are areas, and
// every area hosts any editor type. All operations are tree edits, so docking works anywhere:
//
//   Split  : any area can be divided horizontally / vertically (new area clones the editor type)
//   Resize : every divider can be dragged (minimum sizes are enforced)
//   Close  : an area is removed and its sibling absorbs the space ("join")
//   Dock   : drag an area by its header onto any other area edge (split), its centre (swap),
//            or the outer window edge (becomes a full-length strip)
//   Maximize / restore one area
//
// Several workspaces each own an independent layout (like Blender's workspace tabs).
#pragma once
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

#include "studio/ui.h"

namespace nt::studio {

enum class Editor : int {
    Viewport = 0, Graph, Attitude, GroundTrack, Console, Faults, Command, Planner, Properties, Injection, Link, Validation, Timeline, Diagnostics, kCount
};
inline const char* EditorName(Editor e) {
    static const char* n[] = {"3D Viewport", "Telemetry Graph", "Attitude & Actuators", "Ground Track", "Console", "Fault Reports", "Command Interface",
                              "Mission Planner", "Properties", "Fault Injection", "Link / HIL", "Validation", "Timeline", "Diagnostics"};
    return n[static_cast<int>(e)];
}
inline const char* EditorShort(Editor e) {
    static const char* n[] = {"3D", "Graph", "Attitude", "Track", "Console", "Faults", "Command", "Planner", "Props", "Inject", "Link", "Validate", "Timeline", "Diag"};
    return n[static_cast<int>(e)];
}

// Per-area editor state (camera, selected channels, scroll positions...). Plain data so layouts can be copied and saved.
struct AreaState {
    // 3D viewport
    float yaw = 0.7f, pitch = 0.45f, dist = 3.2f, pan_x = 0, pan_y = 0;
    int view_mode = 0;                 // 0 orbit overview, 1 spacecraft close-up
    bool show_trail = true, show_orbit = true, show_axes = true, show_vectors = true, show_gs = true, show_grid = false, follow = true;
    // graph
    std::vector<int> channels;
    float window = 120.0f;
    bool paused = false, autoscale = true, picker_open = false, fill_zero = true;
    float frozen_t = 0, ymin = -1, ymax = 1, pick_scroll = 0;
    // generic
    float scroll = 0;
    bool open[16] = {true, true, true, true, true, true, true, true, true, true, true, true, true, true, true, true};
    int tab = 0, sel = 0;
    // console
    std::string input;
    std::vector<std::string> history;
    int hist_pos = -1;
    bool f_info = true, f_warn = true, f_crit = true, f_sec = true, f_cmd = true, follow_log = true;
    // misc editor-private numbers (target attitude, etc.)
    double d[8] = {0, 0, 0, 0, 0, 0, 0, 0};
};

struct Area {
    int id = 0;
    Editor type = Editor::Viewport;
    AreaState st;
};

struct Node {
    Area* area = nullptr;                 // leaf when non-null
    bool vertical_divider = true;         // internal: true = children side by side (a left, b right); false = stacked (a top, b bottom)
    float ratio = 0.5f;
    std::unique_ptr<Node> a, b;
    Node* parent = nullptr;
    Rect rect;                            // assigned by Layout()
    bool leaf() const { return area != nullptr; }
};

enum class DropZone { None, Center, Left, Right, Top, Bottom, RootLeft, RootRight, RootTop, RootBottom };

struct Workspace {
    std::string name;
    std::unique_ptr<Node> root;
    std::unordered_map<int, std::unique_ptr<Area>> areas;
    int maximized = -1;
    int next_id = 1;

    Area* NewArea(Editor t) {
        auto a = std::make_unique<Area>();
        a->id = next_id++;
        a->type = t;
        Area* p = a.get();
        areas[p->id] = std::move(a);
        return p;
    }
    static std::unique_ptr<Node> Leaf(Area* a) { auto n = std::make_unique<Node>(); n->area = a; return n; }

    // ---- construction helpers for presets
    Node* SplitNode(Node* leaf, bool vertical_divider, float ratio, Editor new_type, bool new_first = false) {
        Area* moved = leaf->area;
        Area* fresh = NewArea(new_type);
        leaf->area = nullptr;
        leaf->vertical_divider = vertical_divider;
        leaf->ratio = ratio;
        leaf->a = Leaf(new_first ? fresh : moved);
        leaf->b = Leaf(new_first ? moved : fresh);
        leaf->a->parent = leaf; leaf->b->parent = leaf;
        return new_first ? leaf->a.get() : leaf->b.get();
    }
    // split an existing area; the new half is a clone of its editor type (with copied state)
    Area* SplitArea(Node* leaf, bool vertical_divider, float ratio = 0.5f) {
        Editor t = leaf->area->type;
        AreaState copy = leaf->area->st;
        Node* n = SplitNode(leaf, vertical_divider, ratio, t);
        n->area->st = copy;
        return n->area;
    }

    // ---- structural edits
    static Node* Sibling(Node* n) { return n->parent ? (n->parent->a.get() == n ? n->parent->b.get() : n->parent->a.get()) : nullptr; }
    // Detach a leaf from the tree (its sibling takes the parent's place). Area ownership is untouched.
    bool Detach(Node* leaf) {
        Node* p = leaf->parent;
        if (!p) return false;
        Node* sib = Sibling(leaf);
        std::unique_ptr<Node> keep_a, keep_b;
        // move the sibling's content up into the parent node
        if (sib->leaf()) { p->area = sib->area; p->a.reset(); p->b.reset(); }
        else {
            p->vertical_divider = sib->vertical_divider;
            p->ratio = sib->ratio;
            std::unique_ptr<Node> sa = std::move(sib->a), sb = std::move(sib->b);
            p->a = std::move(sa); p->b = std::move(sb);
            p->a->parent = p; p->b->parent = p;
        }
        return true;
    }
    bool Close(Node* leaf) {
        if (!leaf->parent) return false;   // never close the last area
        int id = leaf->area->id;
        if (maximized == id) maximized = -1;
        if (!Detach(leaf)) return false;
        areas.erase(id);
        return true;
    }
    Node* FindLeaf(Node* n, int area_id) {
        if (!n) return nullptr;
        if (n->leaf()) return n->area->id == area_id ? n : nullptr;
        if (Node* f = FindLeaf(n->a.get(), area_id)) return f;
        return FindLeaf(n->b.get(), area_id);
    }
    Node* FindLeaf(int area_id) { return FindLeaf(root.get(), area_id); }

    // Move `src`'s area next to / into `dst` according to the drop zone.
    void Dock(Node* src, Node* dst, DropZone z) {
        if (!src || !dst || src == dst || z == DropZone::None) return;
        Area* moving = src->area;
        if (z == DropZone::Center) { std::swap(src->area, dst->area); return; }
        // detaching may rewrite nodes in place, so remember the target by area id
        int dst_id = dst->area->id;
        if (!src->parent) return;
        if (!Detach(src)) return;
        Node* target = FindLeaf(dst_id);
        if (!target) return;
        bool vert = (z == DropZone::Left || z == DropZone::Right);
        bool first = (z == DropZone::Left || z == DropZone::Top);
        Area* tgt_area = target->area;
        target->area = nullptr;
        target->vertical_divider = vert;
        target->ratio = first ? 0.38f : 0.62f;
        target->a = Leaf(first ? moving : tgt_area);
        target->b = Leaf(first ? tgt_area : moving);
        target->a->parent = target; target->b->parent = target;
    }
    void DockRoot(Node* src, DropZone z) {
        if (!src || !src->parent) return;
        Area* moving = src->area;
        if (!Detach(src)) return;
        bool vert = (z == DropZone::RootLeft || z == DropZone::RootRight);
        bool first = (z == DropZone::RootLeft || z == DropZone::RootTop);
        auto old_root = std::move(root);
        auto nr = std::make_unique<Node>();
        nr->vertical_divider = vert;
        nr->ratio = first ? 0.25f : 0.75f;
        auto leaf = Leaf(moving);
        if (first) { nr->a = std::move(leaf); nr->b = std::move(old_root); } else { nr->a = std::move(old_root); nr->b = std::move(leaf); }
        nr->a->parent = nr.get(); nr->b->parent = nr.get();
        root = std::move(nr);
    }

    // ---- geometry
    static constexpr float kGap = 4.0f;
    void Layout(const Rect& r) { LayoutNode(root.get(), r); }
    void LayoutNode(Node* n, const Rect& r) {
        n->rect = r;
        if (n->leaf()) return;
        const float min_w = 120, min_h = 70;
        if (n->vertical_divider) {
            float avail = r.w - kGap;
            float lo = std::min(min_w / std::max(avail, 1.0f), 0.45f);
            n->ratio = std::clamp(n->ratio, lo, 1.0f - lo);
            float aw = std::floor(avail * n->ratio);
            LayoutNode(n->a.get(), {r.x, r.y, aw, r.h});
            LayoutNode(n->b.get(), {r.x + aw + kGap, r.y, avail - aw, r.h});
        } else {
            float avail = r.h - kGap;
            float lo = std::min(min_h / std::max(avail, 1.0f), 0.45f);
            n->ratio = std::clamp(n->ratio, lo, 1.0f - lo);
            float ah = std::floor(avail * n->ratio);
            LayoutNode(n->a.get(), {r.x, r.y, r.w, ah});
            LayoutNode(n->b.get(), {r.x, r.y + ah + kGap, r.w, avail - ah});
        }
    }
    Rect DividerRect(const Node* n) const {
        const Rect& r = n->rect;
        if (n->vertical_divider) { float aw = n->a->rect.w; return {r.x + aw, r.y, kGap, r.h}; }
        float ah = n->a->rect.h;
        return {r.x, r.y + ah, r.w, kGap};
    }
    template <class F> void ForEachLeaf(Node* n, F&& f) {
        if (!n) return;
        if (n->leaf()) { f(n); return; }
        ForEachLeaf(n->a.get(), f); ForEachLeaf(n->b.get(), f);
    }
    template <class F> void ForEachSplit(Node* n, F&& f) {
        if (!n || n->leaf()) return;
        f(n);
        ForEachSplit(n->a.get(), f); ForEachSplit(n->b.get(), f);
    }

    // ---- persistence
    static nlohmann::json StateToJson(const AreaState& s) {
        nlohmann::json j;
        j["yaw"] = s.yaw; j["pitch"] = s.pitch; j["dist"] = s.dist; j["view"] = s.view_mode;
        j["ch"] = s.channels; j["window"] = s.window; j["auto"] = s.autoscale;
        j["trail"] = s.show_trail; j["orbit"] = s.show_orbit; j["axes"] = s.show_axes; j["vec"] = s.show_vectors; j["gs"] = s.show_gs; j["follow"] = s.follow;
        return j;
    }
    static void StateFromJson(const nlohmann::json& j, AreaState& s) {
        auto get = [&](const char* k, auto& v) { if (j.contains(k)) { try { v = j[k].get<std::decay_t<decltype(v)>>(); } catch (...) {} } };
        get("yaw", s.yaw); get("pitch", s.pitch); get("dist", s.dist); get("view", s.view_mode); get("ch", s.channels); get("window", s.window);
        get("auto", s.autoscale); get("trail", s.show_trail); get("orbit", s.show_orbit); get("axes", s.show_axes); get("vec", s.show_vectors);
        get("gs", s.show_gs); get("follow", s.follow);
    }
    nlohmann::json NodeToJson(const Node* n) const {
        nlohmann::json j;
        if (n->leaf()) {
            j["editor"] = static_cast<int>(n->area->type);
            j["state"] = StateToJson(n->area->st);
        } else {
            j["v"] = n->vertical_divider; j["ratio"] = n->ratio;
            j["a"] = NodeToJson(n->a.get()); j["b"] = NodeToJson(n->b.get());
        }
        return j;
    }
    std::unique_ptr<Node> NodeFromJson(const nlohmann::json& j, Node* parent, int depth = 0) {
        if (depth > 16) return nullptr;
        auto n = std::make_unique<Node>();
        n->parent = parent;
        if (j.contains("editor")) {
            int t = j["editor"].get<int>();
            if (t < 0 || t >= static_cast<int>(Editor::kCount)) t = 0;
            n->area = NewArea(static_cast<Editor>(t));
            if (j.contains("state")) StateFromJson(j["state"], n->area->st);
        } else {
            n->vertical_divider = j.value("v", true);
            n->ratio = std::clamp(j.value("ratio", 0.5f), 0.05f, 0.95f);
            n->a = NodeFromJson(j["a"], n.get(), depth + 1);
            n->b = NodeFromJson(j["b"], n.get(), depth + 1);
            if (!n->a || !n->b) return nullptr;
        }
        return n;
    }
};

}  // namespace nt::studio
