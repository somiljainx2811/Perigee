// studio/ui.h - a small immediate-mode widget kit for Perigee, built on UiRenderer.
// It adds what a dense engineering UI needs and the gallery did not: clip-aware hit testing,
// popup menus, Blender-style drag-number fields, text entry, scroll regions and bars.
//
// Interaction model: every widget has a 32-bit id (hash of a label plus the id stack). `active`
// is the widget that owns the mouse while a button is held; `focus` owns the keyboard.
#pragma once
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#include "ui/anim.h"
#include "ui/text_input.h"
#include "ui/theme.h"
#include "ui/typography.h"
#include "ui/ui_renderer.h"

namespace nt::studio {

struct Rect {
    float x = 0, y = 0, w = 0, h = 0;
    float r() const { return x + w; }
    float b() const { return y + h; }
    float cx() const { return x + w * 0.5f; }
    float cy() const { return y + h * 0.5f; }
    bool Contains(float px, float py) const { return px >= x && px < x + w && py >= y && py < y + h; }
    Rect Inset(float d) const { return {x + d, y + d, std::max(0.0f, w - 2 * d), std::max(0.0f, h - 2 * d)}; }
    Rect Inset(float dx, float dy) const { return {x + dx, y + dy, std::max(0.0f, w - 2 * dx), std::max(0.0f, h - 2 * dy)}; }
    Rect Intersect(const Rect& o) const {
        float x0 = std::max(x, o.x), y0 = std::max(y, o.y), x1 = std::min(r(), o.r()), y1 = std::min(b(), o.b());
        return {x0, y0, std::max(0.0f, x1 - x0), std::max(0.0f, y1 - y0)};
    }
};

inline UiColor A(UiColor c, float a) { c.a *= a; return c; }
inline UiColor Mix(UiColor a, UiColor b, float t) { return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, a.a + (b.a - a.a) * t}; }
inline UiColor Rgb(float r, float g, float b, float a = 1) { return {r, g, b, a}; }

inline uint32_t Hash(const char* s, uint32_t seed = 2166136261u) {
    uint32_t h = seed;
    while (*s) { h ^= static_cast<uint8_t>(*s++); h *= 16777619u; }
    return h ? h : 1;
}

struct MenuItem {
    std::string label;
    bool checked = false, enabled = true, separator = false;
};

constexpr float kRow = 24.0f;       // standard control height
constexpr float kFont = 12.5f;
constexpr float kSmall = 11.0f;
constexpr float kMd = 17.0f;

// Left-to-right layout that wraps to a new row when the next item does not fit: toolbars never overlap or get cut off.
struct Flow {
    float x0, y0, w, x, y, row_h, gap;
    Flow(const Rect& area, float row_height = 24, float gap_ = 4) : x0(area.x), y0(area.y), w(area.w), x(area.x), y(area.y), row_h(row_height), gap(gap_) {}
    Rect Next(float width, float h = -1) {
        width = std::min(width, w);
        if (x > x0 && x + width > x0 + w + 0.5f) { x = x0; y += row_h + gap; }
        Rect r{x, y, width, h < 0 ? row_h : h};
        x += width + gap;
        return r;
    }
    float Bottom() const { return y + row_h; }
    float Height() const { return Bottom() - y0; }
};

class Ui {
public:
    UiRenderer* r = nullptr;
    const theme::Palette* P = nullptr;
    UiInput in;
    float dt = 0.016f, wheel = 0;
    double time = 0;
    uint32_t active = 0, focus = 0;
    bool wheel_used = false;
    std::function<void(const std::string&)> copy;

    // ---------------------------------------------------------------- frame
    void Begin(UiRenderer* ren, const theme::Palette* pal, const UiInput& input, float wheel_dy, float dt_) {
        r = ren; P = pal; in = input; wheel = wheel_dy; dt = dt_; time += dt_;
        wheel_used = false;
        clip_.clear();
        id_stack_.clear();
        result_idx_ = -1;
        if (popup_result_pending_) { result_idx_ = popup_result_; result_owner_ = popup_owner_; popup_result_pending_ = false; }
        else result_owner_ = 0;
        edit.caret_blink += dt;
    }
    // Draws the popup (always topmost) and settles interaction state.
    void End() {
        if (popup_open_) DrawPopup();
        if (!in.mouse_down) active = 0;
        if (focus && !focus_claimed_) {
            // either the user clicked elsewhere, or the focused widget vanished this frame (area closed, tab switched):
            // commit only in the first case - a vanished widget's target pointer may no longer be valid
            if (in.pressed) CommitEdit(); else { edit_target_ = nullptr; edit_is_text_ = false; }
            focus = 0;
        }
        focus_claimed_ = false;
    }
    bool PopupOpen() const { return popup_open_; }

    // ---------------------------------------------------------------- ids
    void PushId(uint32_t v) { id_stack_.push_back(v); }
    void PopId() { if (!id_stack_.empty()) id_stack_.pop_back(); }
    uint32_t Id(const char* label) const {
        uint32_t h = 2166136261u;
        for (uint32_t s : id_stack_) { h ^= s; h *= 16777619u; }
        return Hash(label, h);
    }
    uint32_t Id(const std::string& s) const { return Id(s.c_str()); }

    // ---------------------------------------------------------------- clipping / hit testing
    void PushClip(const Rect& rc) {
        Rect c = clip_.empty() ? rc : rc.Intersect(clip_.back());
        clip_.push_back(c);
        r->PushScissor(c.x, c.y, c.w, c.h);
    }
    void PopClip() { if (!clip_.empty()) { clip_.pop_back(); r->PopScissor(); } }
    bool Hot(const Rect& rc, uint32_t id = 0) const {
        if (popup_open_) return false;
        if (active && active != id) return false;
        if (!rc.Contains(in.mouse_x, in.mouse_y)) return false;
        if (!clip_.empty() && !clip_.back().Contains(in.mouse_x, in.mouse_y)) return false;
        return true;
    }
    bool Hovering(const Rect& rc) const { return Hot(rc, active); }
    // consumes the mouse wheel for the hovered region (only one consumer per frame)
    float TakeWheel(const Rect& rc) {
        if (wheel_used || wheel == 0 || !Hot(rc, active)) return 0;
        wheel_used = true;
        return wheel;
    }

    // ---------------------------------------------------------------- drawing helpers
    void Fill(const Rect& rc, UiColor c, float radius = 0) {
        if (radius > 0.5f) r->DrawRoundedRect(rc.x, rc.y, rc.w, rc.h, radius, c); else r->DrawRect(rc.x, rc.y, rc.w, rc.h, c);
    }
    void Stroke(const Rect& rc, UiColor c, float radius = 4, float th = 1) { r->DrawRoundedRectOutline(rc.x, rc.y, rc.w, rc.h, radius, th, c); }
    void Text(float x, float y, const std::string& s, UiColor c, float size = kFont, Face face = Face::Regular) { r->DrawText(x, y, s, c, size, face); }
    float TextW(const std::string& s, float size = kFont, Face face = Face::Regular) const { return r->MeasureText(s, size, face); }
    // vertically centred in a rect
    void TextIn(const Rect& rc, const std::string& s, UiColor c, float size = kFont, int align = 0, Face face = Face::Regular, float pad = 8) {
        float w = TextW(s, size, face);
        float x = align == 0 ? rc.x + pad : (align == 1 ? rc.cx() - w * 0.5f : rc.r() - pad - w);
        r->DrawText(x, rc.y + (rc.h - size) * 0.5f - 0.5f, s, c, size, face);
    }
    // text truncated with an ellipsis to fit
    std::string Fit(const std::string& s, float max_w, float size = kFont) const {
        if (TextW(s, size) <= max_w) return s;
        std::string t = s;
        while (t.size() > 1 && TextW(t + "...", size) > max_w) t.pop_back();
        return t + "...";
    }
    void HLine(float x, float y, float w, UiColor c) { r->DrawRect(x, y, w, 1, c); }
    void VLine(float x, float y, float h, UiColor c) { r->DrawRect(x, y, 1, h, c); }
    void Led(float cx, float cy, float rad, UiColor c, bool lit = true) {
        if (lit) r->DrawCircle(cx, cy, rad + 2.5f, A(c, 0.22f));
        r->DrawCircle(cx, cy, rad, lit ? c : A(P->text_faint, 0.5f));
    }

    // ---------------------------------------------------------------- widgets
    // style: 0 normal, 1 accent, 2 danger, 3 ghost, 4 selected(toggled on)
    bool Button(const Rect& rc, const std::string& label, int style = 0, bool enabled = true, const char* id_extra = "") {
        uint32_t id = Id(label + id_extra);
        bool hot = enabled && Hot(rc, id);
        if (hot && in.pressed) active = id;
        bool clicked = false;
        if (active == id && in.clicked) { clicked = hot; }
        bool down = active == id && hot;
        UiColor bg, fg = P->text_primary, bd = P->border_soft;
        switch (style) {
            case 1: bg = hot ? P->accent_hover : P->accent; fg = P->on_accent; bd = A(bg, 0); break;
            case 2: bg = hot ? Mix(P->danger, P->surface, 0.15f) : A(P->danger, 0.85f); fg = Rgb(1, 1, 1); bd = A(bg, 0); break;
            case 3: bg = hot ? P->surface_hover : A(P->surface, 0); bd = A(P->border_soft, 0); break;
            case 4: bg = hot ? P->accent_hover : P->accent_soft; fg = P->accent_text; bd = A(P->accent, 0.6f); break;
            default: bg = hot ? P->surface_hover : P->surface_alt; break;
        }
        if (down) bg = Mix(bg, Rgb(0, 0, 0), 0.12f);
        if (!enabled) { fg = P->text_faint; bg = A(bg, 0.5f); }
        Fill(rc, bg, 4);
        if (bd.a > 0.01f) Stroke(rc, bd, 4);
        TextIn(rc, Fit(label, rc.w - 8), fg, kFont, 1);
        return clicked && enabled;
    }
    bool Toggle(const Rect& rc, const std::string& label, bool* v, const char* id_extra = "") {
        if (Button(rc, label, *v ? 4 : 0, true, id_extra)) { *v = !*v; return true; }
        return false;
    }
    // checkbox with label; returns true when toggled. width of the whole widget is returned via *w_out
    bool Check(float x, float y, const std::string& label, bool* v, float* w_out = nullptr, bool enabled = true) {
        float w = 22 + TextW(label) + 6;
        Rect rc{x, y, w, 20};
        uint32_t id = Id(label);
        bool hot = enabled && Hot(rc, id);
        if (hot && in.pressed) active = id;
        bool changed = false;
        if (active == id && in.clicked && hot) { *v = !*v; changed = true; }
        Rect bx{x, y + 3, 14, 14};
        Fill(bx, *v ? P->accent : (hot ? P->surface_hover : P->surface_alt), 3);
        Stroke(bx, *v ? A(P->accent, 0) : P->border, 3);
        if (*v) {
            r->DrawLine(bx.x + 3, bx.y + 7.5f, bx.x + 6, bx.y + 10.5f, 1.8f, P->on_accent);
            r->DrawLine(bx.x + 6, bx.y + 10.5f, bx.x + 11.5f, bx.y + 3.5f, 1.8f, P->on_accent);
        }
        Text(x + 21, y + 2, label, enabled ? P->text_primary : P->text_faint);
        if (w_out) *w_out = w;
        return changed;
    }
    // Word-wrapped paragraph; returns the height used. Long help text wraps instead of being cut off or overlapping.
    float Para(float x, float y, float max_w, const std::string& text, UiColor col, float size = kSmall, float line_h = 15) {
        if (max_w < 30) return 0;
        float cy = y; std::string line, word;
        auto flush = [&] { if (!line.empty()) { r->DrawText(x, cy, line, col, size, Face::Regular); cy += line_h; line.clear(); } };
        auto add = [&](const std::string& w) {
            std::string t = line.empty() ? w : line + " " + w;
            if (TextW(t, size) > max_w && !line.empty()) { flush(); line = w; } else line = t;
        };
        for (char ch : text) { if (ch == ' ') { if (!word.empty()) add(word); word.clear(); } else word += ch; }
        if (!word.empty()) add(word);
        flush();
        return cy - y;
    }
    float CheckW(const std::string& label) const { return 22 + TextW(label) + 6; }
    // dropdown: returns the (possibly new) selected index
    int Dropdown(const Rect& rc, const std::vector<std::string>& items, int sel, const char* id_extra = "") {
        uint32_t id = Id(std::string("dd") + id_extra) ^ static_cast<uint32_t>(rc.x * 7 + rc.y * 13);
        if (result_owner_ == id && result_idx_ >= 0 && result_idx_ < static_cast<int>(items.size())) { sel = result_idx_; result_owner_ = 0; }
        bool hot = Hot(rc, id);
        bool open = popup_open_ && popup_owner_ == id;
        if (hot && in.pressed) active = id;
        if (active == id && in.clicked && hot) {
            std::vector<MenuItem> mi;
            for (size_t i = 0; i < items.size(); ++i) { MenuItem m; m.label = items[i]; m.checked = static_cast<int>(i) == sel; mi.push_back(m); }
            OpenPopup(id, rc, mi);
        }
        Fill(rc, hot || open ? P->surface_hover : P->surface_alt, 4);
        Stroke(rc, open ? P->accent : P->border_soft, 4);
        std::string cur = (sel >= 0 && sel < static_cast<int>(items.size())) ? items[sel] : "-";
        TextIn(rc, Fit(cur, rc.w - 26), P->text_primary);
        float ax = rc.r() - 13, ay = rc.cy();
        r->DrawTriangle(ax - 3.5f, ay - 2, ax + 3.5f, ay - 2, ax, ay + 2.5f, P->text_muted);
        return sel;
    }
    // Opens a popup menu; the chosen index is delivered next frame through MenuResult(id).
    void OpenPopup(uint32_t owner, const Rect& anchor, const std::vector<MenuItem>& items) {
        popup_open_ = true; popup_owner_ = owner; popup_anchor_ = anchor; popup_items_ = items; popup_hover_ = -1; active = 0;
        popup_just_opened_ = true;
    }
    bool MenuResult(uint32_t owner, int* index) {
        if (result_owner_ == owner && result_idx_ >= 0) { *index = result_idx_; result_owner_ = 0; return true; }
        return false;
    }

    // Blender-style number field: drag horizontally to change, click to type. Returns true when changed.
    bool Drag(const Rect& rc, const std::string& label, double* v, double lo, double hi, double per_px, const char* fmt = "%.2f", const char* unit = "") {
        uint32_t id = Id(label) ^ static_cast<uint32_t>(rc.x * 3 + rc.y * 5);
        bool changed = false;
        if (focus == id) {
            focus_claimed_ = true;
            edit_target_ = v; edit_lo_ = lo; edit_hi_ = hi;   // refreshed every frame the widget is alive
            Fill(rc, P->surface, 4); Stroke(rc, P->accent, 4);
            DrawEditText(rc.Inset(6, 0), rc.h);
            return false;
        }
        bool hot = Hot(rc, id);
        if (hot && in.pressed) { active = id; drag_start_x_ = in.mouse_x; drag_start_v_ = *v; drag_moved_ = false; }
        if (active == id) {
            float dx = in.mouse_x - drag_start_x_;
            if (std::fabs(dx) > 3) drag_moved_ = true;
            if (drag_moved_ && in.mouse_down) {
                double nv = std::clamp(drag_start_v_ + dx * per_px * (in.shift ? 0.1 : 1.0), lo, hi);
                if (nv != *v) { *v = nv; changed = true; }
            }
            if (in.clicked && !drag_moved_ && hot) {   // plain click: type a value
                char b[64]; std::snprintf(b, sizeof b, "%g", *v);
                BeginEdit(id, b);
                edit_target_ = v; edit_lo_ = lo; edit_hi_ = hi;
            }
        }
        bool act = active == id && drag_moved_;
        Fill(rc, act ? P->accent_soft : (hot ? P->surface_hover : P->surface_alt), 4);
        Stroke(rc, act ? P->accent : P->border_soft, 4);
        char b[64]; std::snprintf(b, sizeof b, fmt, *v);
        std::string val = std::string(b) + (unit[0] ? std::string(" ") + unit : "");
        // the value always wins; the label shrinks (or disappears) so the two can never overlap
        float vw = TextW(val, kFont);
        float label_room = rc.w - vw - 20;
        if (label_room > 16) TextIn(rc, Fit(label, label_room, kSmall), P->text_muted, kSmall, 0);
        TextIn(rc, Fit(val, rc.w - 10), P->text_primary, kFont, 2);
        return changed;
    }
    // Text field. Returns true on Enter. `submit_clears` keeps the console-style behaviour.
    bool Field(const Rect& rc, std::string* s, const char* hint = "", bool submit_clears = false) {
        uint32_t id = Id(std::string("fld") + hint) ^ static_cast<uint32_t>(rc.x * 3 + rc.y * 5);
        bool hot = Hot(rc, id);
        bool submitted = false;
        if (hot && in.pressed) { focus_claimed_ = true; if (focus != id) { BeginEdit(id, *s); edit_str_ = s; edit_is_text_ = true; } }
        Fill(rc, P->surface, 4);
        Stroke(rc, focus == id ? P->accent : P->border_soft, 4);
        if (focus == id) {
            focus_claimed_ = true;
            edit_str_ = s;
            DrawEditText(rc.Inset(8, 0), rc.h);
            if (enter_pressed_) {
                enter_pressed_ = false; submitted = true;
                *s = edit.buffer;
                if (submit_clears) { s->clear(); edit.SetText(""); }
            } else *s = edit.buffer;
        } else if (s->empty()) TextIn(rc, hint, P->text_faint);
        else TextIn(rc, Fit(*s, rc.w - 16), P->text_primary);
        return submitted;
    }

    void Bar(const Rect& rc, float frac, UiColor c, float lo_mark = -1, float hi_mark = -1) {
        Fill(rc, P->surface_alt, 3);
        frac = std::clamp(frac, 0.0f, 1.0f);
        if (frac > 0) Fill({rc.x, rc.y, std::max(2.0f, rc.w * frac), rc.h}, c, 3);
        (void)lo_mark; (void)hi_mark;
    }
    // bipolar bar centred on zero, value in [-1, 1]
    void BiBar(const Rect& rc, float v, UiColor c) {
        Fill(rc, P->surface_alt, 3);
        v = std::clamp(v, -1.0f, 1.0f);
        float mid = rc.cx();
        if (v >= 0) Fill({mid, rc.y, rc.w * 0.5f * v, rc.h}, c, 2); else Fill({mid + rc.w * 0.5f * v, rc.y, -rc.w * 0.5f * v, rc.h}, c, 2);
        r->DrawRect(mid, rc.y, 1, rc.h, A(P->text_muted, 0.6f));
    }
    // collapsible section header; returns open state
    bool Section(float x, float y, float w, const std::string& label, bool* open) {
        Rect rc{x, y, w, 24};
        uint32_t id = Id("sec" + label);
        bool hot = Hot(rc, id);
        if (hot && in.pressed) active = id;
        if (active == id && in.clicked && hot) *open = !*open;
        Fill(rc, hot ? P->surface_hover : P->surface_alt, 4);
        float ax = x + 12, ay = y + 12;
        if (*open) r->DrawTriangle(ax - 4, ay - 2.5f, ax + 4, ay - 2.5f, ax, ay + 3, P->text_muted);
        else r->DrawTriangle(ax - 2.5f, ay - 4, ax - 2.5f, ay + 4, ax + 3, ay, P->text_muted);
        Text(x + 24, y + 5.5f, label, P->text_primary, kFont, Face::Bold);
        return *open;
    }
    // scroll offset helper for a vertical list. Returns clamped offset.
    float Scroll(const Rect& view, float content_h, float* offset) {
        float max_off = std::max(0.0f, content_h - view.h);
        float w = TakeWheel(view);
        if (w != 0) *offset -= w * 36.0f;
        *offset = std::clamp(*offset, 0.0f, max_off);
        if (max_off > 0) {   // thin scrollbar
            float th = std::max(24.0f, view.h * view.h / content_h);
            float ty = view.y + (view.h - th) * (*offset / max_off);
            r->DrawRoundedRect(view.r() - 5, ty, 3, th, 1.5f, A(P->text_muted, 0.45f));
        }
        return *offset;
    }

    // ---------------------------------------------------------------- keyboard
    widgets::TextEditSession edit;
    void OnChar(unsigned int cp) { if (focus) { edit.FeedChar(cp); edit.ResetBlink(); } }
    void OnKey(int key, int mods) {
        if (!focus) return;
        bool shift = mods & GLFW_MOD_SHIFT, ctrl = mods & GLFW_MOD_CONTROL;
        edit.ResetBlink();
        switch (key) {
            case GLFW_KEY_BACKSPACE: edit.Backspace(ctrl); break;
            case GLFW_KEY_DELETE: edit.Delete(ctrl); break;
            case GLFW_KEY_LEFT: edit.MoveLeft(shift, ctrl); break;
            case GLFW_KEY_RIGHT: edit.MoveRight(shift, ctrl); break;
            case GLFW_KEY_HOME: edit.MoveHome(shift, true); break;
            case GLFW_KEY_END: edit.MoveEnd(shift, true); break;
            case GLFW_KEY_A: if (ctrl) edit.SelectAll(); break;
            case GLFW_KEY_C: if (ctrl && copy) copy(edit.SelectedText()); break;
            case GLFW_KEY_ENTER: case GLFW_KEY_KP_ENTER: enter_pressed_ = true; if (!edit_is_text_) { CommitEdit(); focus = 0; } break;
            case GLFW_KEY_ESCAPE: if (edit_is_text_) { focus = 0; edit_is_text_ = false; } else { focus = 0; edit_target_ = nullptr; } break;
            default: break;
        }
    }
    bool TextFocused() const { return focus != 0; }
    // Arrow-up / arrow-down history is handled by the console through this hook.
    bool EnterPending() const { return enter_pressed_; }

private:
    void BeginEdit(uint32_t id, const std::string& text) {
        focus = id;
        edit.SetText(text);
        edit.SelectAll();
        edit.single_line = true;
        edit.active = true;
        edit_target_ = nullptr;
        edit_is_text_ = false;
        focus_claimed_ = true;
    }
    void CommitEdit() {
        if (edit_target_ && !edit_is_text_) {
            char* end = nullptr;
            double v = std::strtod(edit.buffer.c_str(), &end);
            if (end != edit.buffer.c_str()) *edit_target_ = std::clamp(v, edit_lo_, edit_hi_);
        }
        edit_target_ = nullptr;
        edit_is_text_ = false;
    }
    void DrawEditText(const Rect& rc, float h) {
        PushClip(rc.Inset(-2, 0));
        float size = kFont;
        float ty = rc.y + (h - size) * 0.5f - 0.5f;
        float cx = rc.x;
        if (edit.HasSelection()) {
            float a = TextW(edit.buffer.substr(0, edit.SelectionBegin())), b = TextW(edit.buffer.substr(0, edit.SelectionEnd()));
            Fill({rc.x + a, ty - 1, b - a, size + 3}, A(P->accent, 0.35f));
        }
        float cw = TextW(edit.buffer.substr(0, edit.caret));
        float shift = std::max(0.0f, cw - (rc.w - 6));
        Text(cx - shift, ty, edit.buffer, P->text_primary, size);
        if (std::fmod(edit.caret_blink, 1.1f) < 0.65f) r->DrawRect(cx + cw - shift, ty - 1, 1.5f, size + 3, P->text_primary);
        PopClip();
    }
    void DrawPopup() {
        const float pad = 4, ih = 24, sep = 7;
        float w = popup_anchor_.w;
        float h = pad * 2;
        for (auto& m : popup_items_) { w = std::max(w, TextW(m.label) + 44); h += m.separator ? sep : ih; }
        float x = popup_anchor_.x, y = popup_anchor_.b() + 2;
        if (y + h > r->height() - 4) y = std::max(4.0f, popup_anchor_.y - h - 2);
        if (x + w > r->width() - 4) x = std::max(4.0f, r->width() - 4 - w);
        popup_rect_ = {x, y, w, h};
        r->DrawShadow(x, y, w, h, 6, 18, 0, 6, A(P->shadow, 0.6f));
        Fill(popup_rect_, P->surface, 6);
        Stroke(popup_rect_, P->border, 6);
        float iy = y + pad;
        popup_hover_ = -1;
        bool inside = popup_rect_.Contains(in.mouse_x, in.mouse_y);
        for (size_t i = 0; i < popup_items_.size(); ++i) {
            const MenuItem& m = popup_items_[i];
            if (m.separator) { HLine(x + 8, iy + 3, w - 16, P->border_soft); iy += sep; continue; }
            Rect row{x + 3, iy, w - 6, ih};
            bool hv = inside && m.enabled && row.Contains(in.mouse_x, in.mouse_y);
            if (hv) { popup_hover_ = static_cast<int>(i); Fill(row, P->accent_soft, 4); }
            if (m.checked) r->DrawCircle(x + 14, iy + ih * 0.5f, 2.6f, P->accent_text);
            Text(x + 26, iy + 5.5f, m.label, m.enabled ? P->text_primary : P->text_faint);
            iy += ih;
        }
        if (popup_just_opened_) { popup_just_opened_ = false; return; }   // the opening click must not close it
        if (in.clicked || in.pressed) {
            if (inside && popup_hover_ >= 0) { popup_result_ = popup_hover_; popup_result_pending_ = true; popup_open_ = false; }
            else if (in.pressed && !inside) popup_open_ = false;
        }
    }

    std::vector<uint32_t> id_stack_;
    std::vector<Rect> clip_;
    bool popup_open_ = false, popup_just_opened_ = false, popup_result_pending_ = false;
    uint32_t popup_owner_ = 0, result_owner_ = 0;
    Rect popup_anchor_, popup_rect_;
    std::vector<MenuItem> popup_items_;
    int popup_hover_ = -1, popup_result_ = -1, result_idx_ = -1;
    float drag_start_x_ = 0;
    double drag_start_v_ = 0;
    bool drag_moved_ = false, focus_claimed_ = false, enter_pressed_ = false, edit_is_text_ = false;
    double* edit_target_ = nullptr;
    double edit_lo_ = 0, edit_hi_ = 0;
    std::string* edit_str_ = nullptr;
};

}  // namespace nt::studio
