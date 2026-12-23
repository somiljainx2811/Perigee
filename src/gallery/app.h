// Gallery shell: resizable sidebar, docked tabs, search palette, code panel.
#pragma once
#include <fstream>
#include <set>
#include <functional>
#include "gallery/demos_more.h"
#include "gallery/dock.h"

namespace nt::gallery {

using widgets::PointInRect;
using notes::Dock;
using notes::DockNode;
using notes::PanelKind;
using notes::Side;

struct Entry { const char* name; const char* group; void (*draw)(Ctx&, float, float, float); const char* code; };
static const Entry kEntries[] = {
    {"Buttons", "Inputs", Buttons, "float t = hover.Track(id, hovered, dt);\nDrawRoundedRect(x, y - 2*t, w, h, 8, fill);"},
    {"Switches", "Inputs", Toggles, "knob.Set(on ? 1 : 0);\nknob.Update(dt);\nfloat kx = x + 3 + 20 * knob.value;"},
    {"Slider and ring", "Inputs", Slider, "if (pressed && over) dragging = true;\nlevel = clamp((mouse_x - x) / w, 0, 1);"},
    {"Segmented control", "Inputs", Segments, "seg_x.Set(index * width);\nseg_x.Update(dt);"},
    {"Star rating", "Inputs", Stars, "r = base * (0.6 + 0.4 * EaseOutBack(pop));"},
    {"Text field", "Inputs", TextField, "label_y = Lerp(inside, above, lift);"},
    {"Range slider", "Inputs", RangeSlider, "held = nearer(mouse, lo, hi);"},
    {"Stepper", "Inputs", Stepper, "y = base + (i - shown) * rowHeight;"},
    {"Dropdown", "Inputs", Dropdown, "PushScissor(x, y, w, height * open);"},
    {"Color picker", "Inputs", ColorPicker, "color = Hue(h, s, v);"},
    {"Checklist", "Inputs", Checklist, "tick = stroke(k*2) then stroke(k*2 - 1);"},
    {"Easing curves", "Motion", Easing, "float v = EaseOutBack(t);\nfloat px = from + (to - from) * v;"},
    {"Spotlight", "Motion", Spotlight, "float k = 1 - exp(-10 * dt);\nx += (target - x) * k;"},
    {"Loaders", "Motion", Loaders, "h = 12 + 56 * (0.5 + 0.5 * sin(t*5 + i*0.6));"},
    {"Skeleton", "Motion", Skeleton, "d = fabs(pos - sweep);\ncolor = Lerp(base, shine, max(0, 1 - d*5));"},
    {"Spring trail", "Motion", SpringTrail, "v += ((target - p)*180 - v*12) * dt;"},
    {"Constellation", "Motion", Constellation, "if (d < 70) Line(a, b, Fade(c, 1 - d/70));"},
    {"Bouncing balls", "Motion", Balls, "vy += g*dt; if (y > floor) vy = -vy*0.86;"},
    {"Dot wave", "Motion", DotWave, "hit = 1 - abs(dist - age*speed) / width;"},
    {"Toasts", "Feedback", Toasts, "float in = EaseOutBack(min(1, age * 3));\nfloat x = right - w * in;"},
    {"Accordion", "Feedback", Accordion, "open.Set(expanded ? 1 : 0);\nheight = 26 + 22 * open.value;"},
    {"Hold to confirm", "Feedback", HoldConfirm, "k += dt * (held ? 0.8 : -2);"},
    {"Modal dialog", "Feedback", Modal, "scale = 0.85 + 0.15 * k;"},
    {"Upload progress", "Feedback", Upload, "stripe = fmod(t*40, 24);"},
    {"Magnify dock", "Navigation", MagnifyDock, "size = 30 + 30 * proximity;"},
    {"Radial menu", "Navigation", RadialMenu, "a = i*PI/3 + (1 - k)*2;"},
    {"Drag to reorder", "Navigation", Reorder, "order.insert(slotUnderMouse, held);"},
    {"Bar chart", "Data", Chart, "bar.speed = 6 + i;\nbar.Set(value[i]);\nbar.Update(dt);"},
    {"Donut chart", "Data", Donut, "Arc(cx, cy, r0, r1, a, a + sweep*grow);"},
    {"Live chart", "Data", LiveChart, "v = signal(t + px / 80);"},
    {"Activity heatmap", "Data", Heat, "color = Lerp(base, green, n / 6);"},
};

struct App {
    theme::ThemeState theme;
    widgets::HoverAnimator hover;
    State demo;
    Dock dock;
    std::function<void(const std::string&)> copy;
    AnimFloat side{230, 230, 18};
    float side_width = 230, speed = 1, time = 0, copied = 0;
    bool collapsed = false, resizing = false, palette = false;
    int drag_tab = 0, pick = 0;
    float drag_x = 0, drag_y = 0;
    DockNode* split_drag = nullptr;
    std::string query;
    theme::Palette pal_;
    int accent = 0;
    bool help = false;
    std::set<std::string> favs;
    static UiColor AccentColor(int i) {
        static const UiColor c[6] = {{0.38f, 0.44f, 0.95f, 1}, {0.25f, 0.80f, 0.55f, 1}, {0.96f, 0.38f, 0.62f, 1},
                                     {0.98f, 0.70f, 0.22f, 1}, {0.20f, 0.75f, 0.90f, 1}, {0.62f, 0.42f, 0.96f, 1}};
        return c[i % 6];
    }
    std::unordered_map<int, float> scroll;
    float side_scroll = 0, wheel_ = 0;

    static const Entry* Find(const std::string& n) {
        for (const Entry& e : kEntries) if (n == e.name) return &e;
        return nullptr;
    }
    static std::string Lower(std::string s) {
        for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        return s;
    }
    std::vector<const Entry*> Matches() const {
        std::vector<const Entry*> out;
        for (const Entry& e : kEntries)
            if (Lower(e.name).find(Lower(query)) != std::string::npos) out.push_back(&e);
        return out;
    }
    void Open(const char* name) { dock.Open(PanelKind::Note, name); }
    void Init() {
        std::ifstream st("settings.txt");
        std::string line;
        if (std::getline(st, line) && !line.empty()) accent = std::clamp(std::atoi(line.c_str()), 0, 5);
        while (std::getline(st, line)) if (Find(line)) favs.insert(line);
        std::ifstream f("layout.json");
        auto j = nlohmann::json::parse(f, nullptr, false);
        if (j.is_discarded() || !dock.Load(j)) Open("Buttons");
    }
    void Save() {
        std::ofstream st("settings.txt");
        st << accent << "\n";
        for (const auto& n : favs) st << n << "\n";
 std::ofstream("layout.json") << dock.Save().dump(); }

    // Key codes are GLFW's: 66 B, 80 P, 87 W, 256 Esc, 257 Enter, 259 Backspace, 264/265 Down/Up.
    void Key(int key, bool ctrl) {
        if (key == 290) help = !help;
        else if (key == 256 && help) help = false;
        else if (ctrl && key == 68) {
            if (auto* pn = dock.Find(dock.focused()->active)) {
                if (!favs.erase(pn->path)) favs.insert(pn->path);
            }
        }
        else if (ctrl && key == 80) { palette = !palette; query.clear(); pick = 0; }
        else if (ctrl && key == 66) collapsed = !collapsed;
        else if (ctrl && key == 87) { if (dock.focused()->active > 0) dock.Close(dock.focused()->active); }
        else if (!palette && key == 259) demo.erase = true;
        else if (palette) {
            auto m = Matches();
            if (key == 256) palette = false;
            if (key == 259 && !query.empty()) query.pop_back();
            if (key == 264) ++pick;
            if (key == 265) --pick;
            pick = m.empty() ? 0 : std::clamp(pick, 0, static_cast<int>(m.size()) - 1);
            if (key == 257 && !m.empty()) { Open(m[pick]->name); palette = false; }
        }
    }
    void Char(unsigned cp) {
        if (cp < 32 || cp >= 127) return;
        if (palette) { query += static_cast<char>(cp); pick = 0; }
        else demo.typed += static_cast<char>(cp);
    }

    bool Btn(UiRenderer& ui, const UiInput& in, int id, float x, float y, float w, const std::string& label, float dt) {
        widgets::ButtonSpec b;
        b.id = id; b.x = x; b.y = y; b.w = w; b.h = 30; b.label = label;
        return widgets::DrawButton(ui, hover, pal_, b, in, dt);
    }

    void Panel(Ctx& c, const Entry& e, float x, float y, float w, float h) {
        const auto& p = c.pal;
        c.ui.DrawText(x + 24, y + 18, e.name, p.text_primary, type::kXl, Face::Bold);
        c.Text(x + 24, y + 56, e.group, p.text_muted);
        bool fav = favs.count(e.name) > 0;
        if (Btn(c.ui, c.in, 930020, x + w - 124, y + 20, 100, fav ? "Saved" : "Favorite", c.dt)) {
            if (fav) favs.erase(e.name); else favs.insert(e.name);
        }
        if (fav) c.ui.DrawRoundedRect(x + w - 110, y + 53, 72, 3, 1.5f, p.warning);
        float pw = w - 48, dw = std::min(420.0f, pw - 48);
        c.ui.DrawShadow(x + 24, y + 80, pw, 210, 14, 24, 0, 8, p.shadow);
        c.ui.DrawRoundedRect(x + 24, y + 80, pw, 210, 14, p.surface);
        e.draw(c, x + 24 + (pw - dw) * 0.5f, y + 108, dw);
        const float speeds[3] = {0.25f, 1.0f, 2.0f};
        const char* labels[3] = {"0.25x", "1x", "2x"};
        for (int i = 0; i < 3; ++i) {
            float bx = x + 24 + i * 68;
            if (Btn(c.ui, c.in, 930000 + i, bx, y + 304, 62, labels[i], c.dt)) speed = speeds[i];
            if (speed == speeds[i]) c.ui.DrawRoundedRect(bx + 14, y + 337, 34, 3, 1.5f, p.accent);
        }
        float cy = y + 356;
        c.ui.DrawRoundedRect(x + 24, cy, pw, 96, 12, p.sidebar);
        std::string code = e.code;
        size_t from = 0;
        for (float ly = cy + 16; from < code.size(); ly += 20) {
            size_t to = std::min(code.find('\n', from), code.size());
            c.ui.DrawText(x + 40, ly, code.substr(from, to - from), p.text_muted, type::kSm, Face::Mono);
            from = to + 1;
        }
        if (Btn(c.ui, c.in, 930010, x + w - 108, cy + 8, 76, copied > 0 ? "Copied" : "Copy", c.dt) && copy) {
            copy(code);
            copied = 1.5f;
        }
    }

    void Leaf(UiRenderer& ui, const UiInput& real, const UiInput& in, DockNode& n, float dt) {
        const auto& p = pal_;
        if (real.pressed && PointInRect(real.mouse_x, real.mouse_y, n.x, n.y, n.w, n.h)) dock.Focus(&n);
        ui.PushScissor(n.x, n.y, n.w, n.h);
        ui.DrawRect(n.x, n.y, n.w, 38, p.sidebar);
        float tx = n.x + 6, tw = std::min(170.0f, (n.w - 12) / std::max<size_t>(1, n.tabs.size()));
        int close = 0;
        for (int id : n.tabs) {
            auto* panel = dock.Find(id);
            bool on = id == n.active, over = PointInRect(in.mouse_x, in.mouse_y, tx, n.y + 5, tw - 4, 33);
            if (on || over) ui.DrawRoundedRect(tx, n.y + 5, tw - 4, 36, 8, on ? p.bg : p.surface_hover);
            ui.PushScissor(tx, n.y, tw - 28, 38);
            ui.DrawText(tx + 12, n.y + 15, panel->path, on ? p.text_primary : p.text_muted, type::kSm, Face::Bold);
            ui.PopScissor();
            ui.DrawText(tx + tw - 22, n.y + 14, "x", p.text_faint, type::kSm);
            if (over && in.mouse_x > tx + tw - 30) { if (in.clicked) close = id; }
            else if (over && in.pressed) { n.active = drag_tab = id; drag_x = in.mouse_x; drag_y = in.mouse_y; }
            tx += tw;
        }
        if (auto* panel = dock.Find(n.active)) {
            if (const Entry* e = Find(panel->path)) {
                ui.PushScissor(n.x, n.y + 38, n.w, n.h - 38);
                Ctx c{ui, hover, p, in, demo, dt * speed, time};
                float& off = scroll[n.active];
                if (PointInRect(in.mouse_x, in.mouse_y, n.x, n.y + 38, n.w, n.h - 38)) off -= wheel_ * 48;
                off = std::clamp(off, 0.0f, std::max(0.0f, 476.0f - (n.h - 38)));
                Panel(c, *e, n.x, n.y + 38 - off, n.w, n.h - 38);
                ui.PopScissor();
            }
        } else {
            ui.DrawText(n.x + 24, n.y + 60, "Pick a component on the left, or press Ctrl+P.", p.text_muted, type::kBody);
        }
        ui.PopScissor();
        if (close) dock.Close(close);  // last: may free this node
    }

    void Layout(DockNode& n, float x, float y, float w, float h, const UiInput& in) {
        n.x = x; n.y = y; n.w = w; n.h = h;
        if (n.leaf) return;
        float len = n.horizontal ? w : h, at = len * n.ratio;
        if (in.pressed && PointInRect(in.mouse_x, in.mouse_y, n.horizontal ? x + at - 4 : x,
                                      n.horizontal ? y : y + at - 4, n.horizontal ? 8 : w, n.horizontal ? h : 8))
            split_drag = &n;
        if (split_drag == &n) n.ratio = std::clamp(((n.horizontal ? in.mouse_x - x : in.mouse_y - y)) / len, 0.2f, 0.8f);
        at = len * n.ratio;
        if (n.horizontal) { Layout(*n.a, x, y, at - 1, h, in); Layout(*n.b, x + at + 1, y, w - at - 1, h, in); }
        else { Layout(*n.a, x, y, w, at - 1, in); Layout(*n.b, x, y + at + 1, w, h - at - 1, in); }
    }

    void Frame(UiRenderer& ui, const UiInput& real, double wheel, float dt) {
        wheel_ = palette ? 0.0f : static_cast<float>(wheel);
        theme.Update(dt);
        pal_ = theme.Current();
        pal_.accent = AccentColor(accent);
        pal_.accent_soft = AccentColor(accent);
        pal_.accent_soft.a = 0.2f;
        const auto& p = pal_;
        time += dt * speed;
        copied -= dt;
        UiInput in = real;
        if (palette) { in.mouse_x = in.mouse_y = -1; in.pressed = in.clicked = false; }
        float W = ui.width(), H = ui.height();

        if (in.pressed && !collapsed && std::fabs(in.mouse_x - side.value) < 5) resizing = true;
        if (resizing) {
            side_width = std::clamp(in.mouse_x, 170.0f, 380.0f);
            side.SnapTo(side_width);
        }
        side.Set(collapsed ? 0.0f : side_width);
        side.Update(dt);
        float sw = side.value;

        std::vector<DockNode*> leaves;
        Layout(*dock.root(), sw, 0, W - sw, H, in);
        dock.ForEachLeaf([&](DockNode& n) { leaves.push_back(&n); });
        for (DockNode* n : leaves) {
            size_t before = dock.PanelCount();
            Leaf(ui, real, in, *n, dt);
            if (dock.PanelCount() != before) break;  // tree changed
        }

        if (sw > 1) {
            ui.PushScissor(0, 0, sw, H);
            ui.DrawRect(0, 0, sw, H, p.sidebar);
            ui.DrawText(20, 18, "perigee", p.text_primary, type::kLg, Face::Bold);
            if (Btn(ui, in, 940000, sw - 44, 16, 30, "<", dt)) collapsed = true;
            const float list_h = 30.0f * (sizeof(kEntries) / sizeof(Entry) + favs.size()) + 28 * (5 + (favs.empty() ? 0 : 1)) + 16;
            if (in.mouse_x < sw) side_scroll -= wheel_ * 48;
            side_scroll = std::clamp(side_scroll, 0.0f, std::max(0.0f, list_h - (H - 190)));
            ui.PushScissor(0, 56, sw, std::max(0.0f, H - 190));
            float y = 62 - side_scroll;
            std::string group;
            auto row = [&](const Entry& e, int id) {
                bool over = in.mouse_y > 56 && in.mouse_y < H - 134 && PointInRect(in.mouse_x, in.mouse_y, 8, y, sw - 16, 28);
                bool open = dock.FindPanel(PanelKind::Note, e.name) != 0;
                float t = hover.Track(950000 + id, over, dt);
                UiColor wash = open ? p.accent_soft : p.surface_hover;
                if (!open) wash.a = t;
                ui.DrawRoundedRect(8, y, sw - 16, 28, 7, wash);
                ui.DrawText(20 + 3 * t, y + 7, e.name, open ? p.text_primary : p.text_muted, type::kSm);
                if (over && in.clicked) Open(e.name);
                y += 30;
            };
            if (!favs.empty()) {
                ui.DrawText(20, y + 8, "Favorites", p.warning, type::kXs, Face::Bold);
                y += 28;
                for (const Entry& e : kEntries) if (favs.count(e.name)) row(e, 100 + static_cast<int>(&e - kEntries));
            }
            for (const Entry& e : kEntries) {
                if (group != e.group) {
                    group = e.group;
                    ui.DrawText(20, y + 8, group, p.text_faint, type::kXs, Face::Bold);
                    y += 28;
                }
                row(e, static_cast<int>(&e - kEntries));
            }
            ui.PopScissor();
            for (int i = 0; i < 6; ++i) {
                float cx = 24 + i * ((sw - 48) / 5), cy = H - 112;
                bool over = PointInRect(in.mouse_x, in.mouse_y, cx - 11, cy - 11, 22, 22);
                float k = hover.Track(960000 + i, over, dt);
                if (i == accent) ui.DrawCircle(cx, cy, 12, p.text_primary);
                ui.DrawCircle(cx, cy, 8 + 2 * k, AccentColor(i));
                if (over && in.clicked) accent = i;
            }
            if (Btn(ui, in, 940001, 12, H - 80, sw - 24, "Search  Ctrl+P", dt)) palette = true;
            if (Btn(ui, in, 940002, 12, H - 44, sw - 24, "Toggle theme", dt)) theme.Toggle();
            ui.DrawRect(sw - 1, 0, 1, H, resizing ? p.accent : p.border_soft);
            ui.PopScissor();
        } else if (Btn(ui, in, 940003, W - 40, H - 40, 30, ">", dt)) collapsed = false;

        if (drag_tab) {
            for (DockNode* n : leaves) {
                if (!in.mouse_down && !in.clicked) break;
                if (std::hypot(in.mouse_x - drag_x, in.mouse_y - drag_y) < 8 ||
                    !PointInRect(in.mouse_x, in.mouse_y, n->x, n->y, n->w, n->h)) continue;
                float fx = (in.mouse_x - n->x) / n->w, fy = (in.mouse_y - n->y) / n->h;
                Side s = fx < 0.25f ? Side::Left : fx > 0.75f ? Side::Right
                       : fy < 0.25f ? Side::Top : fy > 0.75f ? Side::Bottom : Side::Center;
                float hx = n->x + (s == Side::Right ? n->w / 2 : 0), hy = n->y + (s == Side::Bottom ? n->h / 2 : 0);
                float hw = s == Side::Left || s == Side::Right ? n->w / 2 : n->w;
                float hh = s == Side::Top || s == Side::Bottom ? n->h / 2 : n->h;
                ui.DrawRoundedRect(hx + 4, hy + 4, hw - 8, hh - 8, 10, p.accent_soft);
                if (in.clicked) { dock.Move(drag_tab, n, s); break; }
            }
            if (!in.mouse_down) drag_tab = 0;
        }
        if (!real.mouse_down) { resizing = false; split_drag = nullptr; }

        if (palette) {
            float bw = 420, bx = (W - bw) / 2;
            auto m = Matches();
            const int first = std::max(0, pick - 9), rows = std::min<int>(10, static_cast<int>(m.size()) - first);
            float bh = 56 + 30.0f * rows;
            ui.DrawRect(0, 0, W, H, p.shadow);
            ui.DrawShadow(bx, 70, bw, bh, 14, 30, 0, 12, p.shadow);
            ui.DrawRoundedRect(bx, 70, bw, bh, 14, p.surface);
            ui.DrawText(bx + 18, 86, query.empty() ? "Search components" : query + "|",
                        query.empty() ? p.text_faint : p.text_primary, type::kMd);
            for (int i = first; i < first + rows; ++i) {
                float ry = 118 + 30.0f * (i - first);
                bool over = PointInRect(real.mouse_x, real.mouse_y, bx + 8, ry, bw - 16, 28);
                if (over || i == pick) ui.DrawRoundedRect(bx + 8, ry, bw - 16, 28, 7, p.accent_soft);
                ui.DrawText(bx + 18, ry + 7, m[i]->name, p.text_primary, type::kSm);
                if (over && real.clicked) { Open(m[i]->name); palette = false; }
            }
            if (real.clicked && !PointInRect(real.mouse_x, real.mouse_y, bx, 70, bw, bh)) palette = false;
        }
        if (help) {
            static const char* keys[7][2] = {{"Ctrl+P", "Search components"}, {"Ctrl+B", "Hide or show sidebar"}, {"Ctrl+W", "Close tab"},
                {"Ctrl+D", "Favorite this component"}, {"F1", "This help"}, {"Drag a tab", "Split or move it"}, {"Drag a divider", "Resize panes"}};
            float bw = 400, bx = (W - bw) / 2, by = 90;
            ui.DrawRect(0, 0, W, H, p.shadow);
            ui.DrawShadow(bx, by, bw, 300, 14, 30, 0, 12, p.shadow);
            ui.DrawRoundedRect(bx, by, bw, 300, 14, p.surface);
            ui.DrawText(bx + 22, by + 20, "Shortcuts", p.text_primary, type::kLg, Face::Bold);
            for (int i = 0; i < 7; ++i) {
                ui.DrawText(bx + 22, by + 68 + i * 30, keys[i][0], p.accent_text, type::kSm, Face::Bold);
                ui.DrawText(bx + 150, by + 68 + i * 30, keys[i][1], p.text_muted, type::kSm);
            }
            if (real.clicked) help = false;
        }
        demo.typed.clear();
        demo.erase = false;
    }
};

}  // namespace nt::gallery
