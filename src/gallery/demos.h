// Component demos. Each draws into a box of width w, about 130px tall.
#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include "ui/geom.h"
#include "ui/widgets.h"

namespace nt::gallery {

inline UiColor Fade(UiColor c, float a) { c.a *= a; return c; }

struct Particle { float x, y, vx, vy, life; };
struct Ripple { float x, y, age; };

struct State {
    std::string typed;  // keyboard input for this frame
    bool erase = false;
    int filter = 0, segment = 0, rating = 3, open = 0;
    AnimFloat filter_x{0, 0, 16}, filter_w{0, 0, 16}, seg_x{0, 0, 18};
    AnimFloat card_x[9], card_y[9], knob[3], acc[3], bars[7], scroll{0, 0, 18};
    bool toggles[3] = {true, false, true};
    bool dragging = false, placed[9] = {}, more_bars = false;
    float level = 0.62f, star_pop = 1.0f, spot_x = 0, spot_y = 0;
    std::vector<Particle> particles;
    std::vector<Ripple> ripples;
    std::vector<float> toasts;  // age of each toast in seconds
};

// Everything one card needs for a frame.
struct Ctx {
    UiRenderer& ui;
    widgets::HoverAnimator& hover;
    const theme::Palette& pal;
    UiInput in;  // copy: pointer is masked outside the viewport
    State& s;
    float dt, t;

    bool Over(float x, float y, float w, float h) const {
        return in.mouse_x >= x && in.mouse_x < x + w && in.mouse_y >= y && in.mouse_y < y + h;
    }
    void Line(float ax, float ay, float bx, float by, float th, UiColor col) {
        int n = 1 + static_cast<int>(std::hypot(bx - ax, by - ay));
        for (int i = 0; i <= n; ++i) ui.DrawCircle(ax + (bx - ax) * i / n, ay + (by - ay) * i / n, th * 0.5f, col);
    }
    void Arc(float cx, float cy, float r0, float r1, UiColor col, float a0, float a1, int) {
        float r = (r0 + r1) * 0.5f;
        int n = 1 + static_cast<int>((a1 - a0) * r);
        for (int i = 0; i <= n; ++i) {
            float a = a0 + (a1 - a0) * i / n;
            ui.DrawCircle(cx + r * std::cos(a), cy + r * std::sin(a), (r1 - r0) * 0.5f, col);
        }
    }
    bool Click(float x, float y, float w, float h) const { return in.clicked && Over(x, y, w, h); }
    void Text(float x, float y, const std::string& str, UiColor c, float size = type::kSm) {
        ui.DrawText(x, y, str, c, size);
    }
    bool Button(int id, float x, float y, float w, const std::string& label, bool primary) {
        float k = hover.Track(id, Over(x, y, w, 34), dt);
        float lift = 2.0f * k;
        ui.DrawRoundedRect(x, y - lift + 4, w, 34, 8, Fade(pal.shadow, 0.3f + 0.5f * k));
        ui.DrawRoundedRect(x, y - lift, w, 34, 8,
                           primary ? LerpColor(pal.accent, UiColor{1, 1, 1, 1}, 0.14f * k)
                                   : LerpColor(pal.surface_alt, pal.surface_hover, k));
        Text(x + (w - ui.MeasureText(label, type::kSm)) * 0.5f, y - lift + 10, label,
             primary ? UiColor{1, 1, 1, 1} : pal.text_primary);
        return Click(x, y, w, 34);
    }
};

inline void Buttons(Ctx& c, float x, float y, float w) {
    float bw = (w - 10) * 0.5f;
    bool a = c.Button(910001, x, y + 8, bw, "Ripple", true);
    bool b = c.Button(910002, x + bw + 10, y + 8, bw, "Quiet", false);
    if (a || b) c.s.ripples.push_back({c.in.mouse_x - x, c.in.mouse_y - y, 0});
    c.ui.PushScissor(x, y, w, 100);
    for (auto& r : c.s.ripples) {
        r.age += c.dt;
        float k = std::clamp(r.age / 0.6f, 0.0f, 1.0f);
        c.ui.DrawCircle(x + r.x, y + r.y, 6 + 70 * EaseOutCubic(k), Fade(c.pal.accent, 0.35f * (1 - k)));
    }
    c.ui.PopScissor();
    c.s.ripples.erase(std::remove_if(c.s.ripples.begin(), c.s.ripples.end(), [](const Ripple& r) { return r.age >= 0.6f; }), c.s.ripples.end());
    c.Text(x, y + 70, "Hover to lift, click to ripple", c.pal.text_muted);
}

inline void Toggles(Ctx& c, float x, float y, float w) {
    const char* names[3] = {"Sync", "Sounds", "Autosave"};
    for (int i = 0; i < 3; ++i) {
        float ry = y + i * 34.0f, sx = x + w - 44;
        if (c.Click(x, ry, w, 28)) c.s.toggles[i] = !c.s.toggles[i];
        AnimFloat& k = c.s.knob[i];
        k.Set(c.s.toggles[i] ? 1.0f : 0.0f);
        k.Update(c.dt);
        c.Text(x, ry + 6, names[i], c.pal.text_primary, type::kBody);
        c.ui.DrawRoundedRect(sx, ry + 2, 44, 24, 12, LerpColor(c.pal.border, c.pal.success, k.value));
        float stretch = 6.0f * std::sin(k.value * kPi);
        c.ui.DrawRoundedRect(sx + 3 + 20 * k.value - stretch * 0.5f, ry + 5, 18 + stretch, 18, 9, {1, 1, 1, 1});
    }
}

inline void Slider(Ctx& c, float x, float y, float w) {
    float tw = w - 90;
    if (c.in.pressed && c.Over(x - 8, y + 30, tw + 16, 30)) c.s.dragging = true;
    if (!c.in.mouse_down) c.s.dragging = false;
    if (c.s.dragging) c.s.level = std::clamp((c.in.mouse_x - x) / tw, 0.0f, 1.0f);
    float v = c.s.level;
    c.ui.DrawRoundedRect(x, y + 42, tw, 6, 3, c.pal.surface_alt);
    c.ui.DrawRoundedRect(x, y + 42, std::max(6.0f, tw * v), 6, 3, c.pal.accent);
    c.ui.DrawCircle(x + tw * v, y + 45, c.s.dragging ? 11.0f : 8.0f, c.pal.text_primary);
    float cx = x + w - 34, cy = y + 45, a = -kPi * 0.5f;
    c.Arc(cx, cy, 25, 33, c.pal.surface_alt, 0, 2 * kPi, 48);
    c.Arc(cx, cy, 25, 33, LerpColor(c.pal.success, c.pal.danger, v), a, a + 2 * kPi * v, 48);
    std::string pct = std::to_string(static_cast<int>(v * 100 + 0.5f)) + "%";
    c.Text(cx - c.ui.MeasureText(pct, type::kSm) * 0.5f, cy - 7, pct, c.pal.text_primary);
    c.Text(x, y + 78, "Drag to set the level", c.pal.text_muted);
}

inline void Segments(Ctx& c, float x, float y, float w) {
    const char* names[3] = {"Day", "Week", "Month"};
    float sw = w / 3;
    c.ui.DrawRoundedRect(x, y + 8, w, 36, 10, c.pal.surface_alt);
    c.s.seg_x.Set(c.s.segment * sw);
    c.s.seg_x.Update(c.dt);
    c.ui.DrawRoundedRect(x + c.s.seg_x.value + 3, y + 11, sw - 6, 30, 8, c.pal.accent);
    for (int i = 0; i < 3; ++i) {
        if (c.Click(x + i * sw, y + 8, sw, 36)) c.s.segment = i;
        c.Text(x + i * sw + (sw - c.ui.MeasureText(names[i], type::kSm)) * 0.5f, y + 19, names[i], c.pal.text_primary);
    }
    const char* total[3] = {"4 tasks", "23 tasks", "97 tasks"};
    c.Text(x, y + 62, total[c.s.segment], c.pal.text_primary, type::kXl);
}

inline void Spotlight(Ctx& c, float x, float y, float w) {
    bool over = c.Over(x, y, w, 108);
    float tx = over ? c.in.mouse_x - x : w * (0.5f + 0.35f * std::cos(c.t));
    float ty = over ? c.in.mouse_y - y : 54 + 30 * std::sin(c.t * 1.4f);
    float k = 1 - std::exp(-10 * c.dt);
    c.s.spot_x += (tx - c.s.spot_x) * k;
    c.s.spot_y += (ty - c.s.spot_y) * k;
    c.ui.PushScissor(x, y, w, 108);
    c.ui.DrawRoundedRect(x, y, w, 108, 10, c.pal.surface_alt);
    for (int i = 6; i > 0; --i)
        c.ui.DrawCircle(x + c.s.spot_x, y + c.s.spot_y, i * 13.0f, Fade(c.pal.accent, 0.07f));
    c.Text(x + 14, y + 80, "Move your pointer here", c.pal.text_primary);
    c.ui.PopScissor();
}

inline void Loaders(Ctx& c, float x, float y, float w) {
    for (int i = 0; i < 8; ++i) {
        float a = c.t * 3 - i * 0.45f;
        c.ui.DrawCircle(x + 40 + 28 * std::cos(a), y + 52 + 28 * std::sin(a), 6 - i * 0.6f,
                        Fade(c.pal.accent, 1 - i * 0.11f));
    }
    float bx = x + 100, step = (w - 100) / 10;
    for (int i = 0; i < 10; ++i) {
        float h = 12 + 56 * (0.5f + 0.5f * std::sin(c.t * 5 + i * 0.6f));
        c.ui.DrawRoundedRect(bx + i * step, y + 52 - h * 0.5f, step * 0.55f, h, step * 0.27f,
                             LerpColor(c.pal.accent, c.pal.success, i / 9.0f));
    }
}

inline void Chart(Ctx& c, float x, float y, float w) {
    static const float kA[7] = {.4f, .65f, .5f, .9f, .7f, .35f, .55f};
    static const float kB[7] = {.8f, .3f, .95f, .45f, .6f, .85f, .25f};
    float step = w / 7;
    for (int i = 0; i < 7; ++i) {
        AnimFloat& b = c.s.bars[i];
        b.speed = 6.0f + i;
        b.Set(c.s.more_bars ? kB[i] : kA[i]);
        b.Update(c.dt);
        float h = 64 * b.value, bx = x + i * step;
        bool over = c.Over(bx, y, step, 68);
        c.ui.DrawRoundedRect(bx + 3, y + 68 - h, step - 6, h, 4, over ? c.pal.success : c.pal.accent);
        if (over) c.Text(bx + 3, y + 54 - h, std::to_string(static_cast<int>(b.value * 100)), c.pal.text_primary, type::kXs);
    }
    if (c.Button(910003, x, y + 78, w, "Change data", false)) c.s.more_bars = !c.s.more_bars;
}

inline void Stars(Ctx& c, float x, float y, float w) {
    c.s.star_pop = std::min(1.0f, c.s.star_pop + c.dt * 3);
    float step = std::min(44.0f, w / 5);
    int shown = c.s.rating;
    for (int i = 0; i < 5; ++i)
        if (c.Over(x + i * step, y + 10, step, 44)) {
            shown = i + 1;
            if (c.in.clicked) {
                c.s.rating = i + 1;
                c.s.star_pop = 0;
                for (int p = 0; p < 18; ++p) {
                    float a = p * 2 * kPi / 18;
                    c.s.particles.push_back({i * step + step * 0.5f, 32, std::cos(a) * 110, std::sin(a) * 110, 1});
                }
            }
        }
    for (int i = 0; i < 5; ++i) {
        float cx = x + i * step + step * 0.5f, cy = y + 32;
        float r = 15 * (i < c.s.rating ? 0.6f + 0.4f * EaseOutBack(c.s.star_pop) : 1.0f);
        UiColor col = i < shown ? c.pal.warning : c.pal.border;
        float px[10], py[10];
        for (int k = 0; k < 10; ++k) {
            float a = -kPi / 2 + k * kPi / 5, rr = (k & 1) ? r * 0.45f : r;
            px[k] = cx + rr * std::cos(a);
            py[k] = cy + rr * std::sin(a);
        }
        for (int k = 0; k < 10; ++k) c.Line(px[k], py[k], px[(k + 1) % 10], py[(k + 1) % 10], 2.5f, col);
        if (i < shown) c.ui.DrawCircle(cx, cy, r * 0.45f, col);
    }
    for (auto& p : c.s.particles) {
        p.life -= c.dt * 1.8f;
        p.x += p.vx * c.dt;
        p.y += p.vy * c.dt;
        if (p.life > 0) c.ui.DrawCircle(x + p.x, y + p.y, 3 * p.life, Fade(c.pal.warning, p.life));
    }
    c.s.particles.erase(std::remove_if(c.s.particles.begin(), c.s.particles.end(), [](const Particle& p) { return p.life <= 0; }), c.s.particles.end());
    c.Text(x, y + 72, std::to_string(c.s.rating) + " of 5 stars", c.pal.text_muted);
}

inline void Accordion(Ctx& c, float x, float y, float w) {
    const char* q[3] = {"Keyboard support?", "Does it theme?", "Can it scroll?"};
    const char* a[3] = {"Pointer only for now.", "Yes, dark and light.", "Yes, smoothly."};
    for (int i = 0; i < 3; ++i) {
        AnimFloat& k = c.s.acc[i];
        k.Set(c.s.open == i ? 1.0f : 0.0f);
        k.Update(c.dt);
        if (c.Click(x, y, w, 26)) c.s.open = c.s.open == i ? -1 : i;
        c.ui.DrawRoundedRect(x, y, w, 26 + 22 * k.value, 7, c.pal.surface_alt);
        c.Text(x + 10, y + 7, q[i], c.pal.text_primary);
        c.Text(x + w - 18, y + 7, c.s.open == i ? "-" : "+", c.pal.text_muted);
        if (k.value > 0.6f) c.Text(x + 10, y + 27, a[i], Fade(c.pal.text_muted, k.value));
        y += 30 + 22 * k.value;
    }
}


inline void Easing(Ctx& c, float x, float y, float w) {
    const char* names[4] = {"linear", "outCubic", "outBack", "inOutQuad"};
    float p = std::clamp(std::fmod(c.t * 0.6f, 1.5f), 0.0f, 1.0f);
    float v[4] = {p, EaseOutCubic(p), EaseOutBack(p), EaseInOutQuad(p)};
    for (int i = 0; i < 4; ++i) {
        float ry = y + i * 28.0f;
        c.Text(x, ry, names[i], c.pal.text_muted);
        c.ui.DrawRoundedRect(x + 90, ry + 6, w - 90, 3, 1.5f, c.pal.surface_alt);
        c.ui.DrawCircle(x + 98 + (w - 130) * v[i], ry + 7, 8, c.pal.accent);
    }
}

inline void Toasts(Ctx& c, float x, float y, float w) {
    if (c.Button(910004, x, y + 4, w, "Show a toast", true) && c.s.toasts.size() < 3) c.s.toasts.push_back(0);
    float ty = y + 48;
    for (float& age : c.s.toasts) {
        age += c.dt;
        float in = EaseOutBack(std::min(1.0f, age * 3)), a = std::clamp((3.0f - age) * 2, 0.0f, 1.0f);
        float tx = x + (1 - in) * w * 0.5f;
        c.ui.DrawShadow(tx, ty, w, 28, 8, 12, 0, 4, Fade(c.pal.shadow, a));
        c.ui.DrawRoundedRect(tx, ty, w, 28, 8, Fade(c.pal.surface_alt, a));
        c.ui.DrawRoundedRect(tx, ty, 4, 28, 2, Fade(c.pal.success, a));
        c.Text(tx + 14, ty + 7, "Changes saved", Fade(c.pal.text_primary, a));
        ty += 32;
    }
    c.s.toasts.erase(std::remove_if(c.s.toasts.begin(), c.s.toasts.end(), [](float a) { return a >= 3; }), c.s.toasts.end());
}

inline void Skeleton(Ctx& c, float x, float y, float w) {
    float sweep = std::fmod(c.t * 0.8f, 1.4f) - 0.2f;
    c.ui.DrawCircle(x + 22, y + 26, 22, c.pal.surface_alt);
    for (int row = 0; row < 4; ++row) {
        float rx = row < 2 ? x + 56 : x, ry = y + (row < 2 ? 10 + row * 22 : 16 + row * 22);
        float rw = (x + w - rx) * (row % 2 ? 0.65f : 1.0f);
        for (int i = 0; i < 24; ++i) {
            float d = std::fabs((rx + rw * i / 24 - x) / w - sweep);
            c.ui.DrawRect(rx + rw * i / 24, ry, rw / 24 + 0.5f, 12,
                          LerpColor(c.pal.surface_alt, c.pal.border, std::max(0.0f, 1 - d * 5)));
        }
    }
}

}  // namespace nt::gallery
