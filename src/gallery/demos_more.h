// More demos. Same contract as demos.h: a box of width w, about 180px tall.
#pragma once
#include "gallery/demos.h"

namespace nt::gallery {

inline float Ease(float& v, float to, float dt, float speed = 14) { return v += (to - v) * (1 - std::exp(-speed * dt)); }
inline UiColor Hue(float h, float s = 0.7f, float v = 0.95f) {
    auto f = [&](float n) { float k = std::fmod(n + h * 6, 6.0f); return v - v * s * std::max(0.0f, std::min({k, 4 - k, 1.0f})); };
    return {f(5), f(3), f(1), 1};
}
inline float Rand(int i) { float v = std::sin(i * 127.1f) * 43758.5f; return v - std::floor(v); }

inline void TextField(Ctx& c, float x, float y, float w) {
    static std::string text; static bool focus; static float lift;
    if (c.in.clicked) focus = c.Over(x, y + 20, w, 44);
    if (focus) {
        text += c.s.typed;
        if (c.s.erase && !text.empty()) text.pop_back();
        if (text.size() > 32) text.resize(32);
    }
    Ease(lift, focus || !text.empty(), c.dt);
    c.ui.DrawRoundedRect(x, y + 20, w, 44, 10, c.pal.surface_alt);
    c.ui.DrawRoundedRectOutline(x, y + 20, w, 44, 10, focus ? 2.0f : 1.0f, focus ? c.pal.accent : c.pal.border);
    c.Text(x + 14, y + 35 - 33 * lift, "Project name", c.pal.text_muted);
    bool blink = focus && std::fmod(c.t, 1.0f) < 0.5f;
    c.Text(x + 14, y + 34, text + (blink ? "|" : ""), c.pal.text_primary, type::kBody);
    c.ui.DrawRoundedRect(x, y + 74, std::max(4.0f, w * text.size() / 32), 4, 2, LerpColor(c.pal.accent, c.pal.warning, text.size() / 32.0f));
    c.Text(x, y + 88, std::to_string(text.size()) + " / 32  (click, then type)", c.pal.text_muted);
}

inline void RangeSlider(Ctx& c, float x, float y, float w) {
    static float v[2] = {0.2f, 0.7f}; static int held = -1;
    float m = std::clamp((c.in.mouse_x - x) / w, 0.0f, 1.0f);
    if (c.in.pressed && c.Over(x - 10, y + 40, w + 20, 30)) held = std::fabs(m - v[0]) < std::fabs(m - v[1]) ? 0 : 1;
    if (!c.in.mouse_down) held = -1;
    if (held >= 0) v[held] = held ? std::max(m, v[0]) : std::min(m, v[1]);
    c.ui.DrawRoundedRect(x, y + 52, w, 6, 3, c.pal.surface_alt);
    c.ui.DrawRect(x + w * v[0], y + 52, w * (v[1] - v[0]), 6, c.pal.accent);
    for (int i = 0; i < 2; ++i) {
        float px = x + w * v[i];
        c.ui.DrawCircle(px, y + 55, held == i ? 12.0f : 9.0f, c.pal.text_primary);
        c.Text(px - 14, y + 20, "$" + std::to_string(int(v[i] * 500)), c.pal.text_primary);
    }
}

inline void Stepper(Ctx& c, float x, float y, float w) {
    static int n = 3; static float shown = 3;
    if (c.Button(911001, x, y + 40, 60, "-", false)) n = std::max(0, n - 1);
    if (c.Button(911002, x + w - 60, y + 40, 60, "+", true)) n = std::min(99, n + 1);
    Ease(shown, float(n), c.dt);
    c.ui.PushScissor(x + 70, y + 26, w - 140, 62);
    for (int i = int(shown) - 1; i <= int(shown) + 2; ++i)
        if (i >= 0) c.ui.DrawText(x + w / 2 - 14, y + 42 + (i - shown) * 46, std::to_string(i), c.pal.text_primary, type::kXl, Face::Bold);
    c.ui.PopScissor();
}

inline void Dropdown(Ctx& c, float x, float y, float w) {
    static const char* opts[4] = {"Fedora", "Ubuntu", "Arch", "Debian"};
    static int sel; static bool open; static float k;
    Ease(k, open, c.dt);
    c.ui.DrawRoundedRect(x, y, w, 36, 9, c.pal.surface_alt);
    c.Text(x + 14, y + 10, opts[sel], c.pal.text_primary);
    c.Text(x + w - 24, y + 10, open ? "^" : "v", c.pal.text_muted);
    bool was = open;
    if (c.in.clicked) open = c.Over(x, y, w, 36) && !open;
    c.ui.PushScissor(x, y + 40, w, 136 * k);
    for (int i = 0; i < 4; ++i) {
        float ry = y + 42 + i * 33 * k;
        if (c.Over(x, ry, w, 32)) c.ui.DrawRoundedRect(x, ry, w, 32, 8, c.pal.accent_soft);
        c.Text(x + 14, ry + 8, opts[i], i == sel ? c.pal.accent_text : c.pal.text_primary);
        if (was && c.Click(x, ry, w, 32)) sel = i;
    }
    c.ui.PopScissor();
}

inline void ColorPicker(Ctx& c, float x, float y, float w) {
    static float h = 0.62f, s = 0.7f;
    if (c.in.mouse_down && c.Over(x, y, w, 24)) h = (c.in.mouse_x - x) / w;
    if (c.in.mouse_down && c.Over(x, y + 36, w, 24)) s = (c.in.mouse_x - x) / w;
    for (int i = 0; i < 90; ++i) {
        c.ui.DrawRect(x + w * i / 90, y, w / 90 + 1, 24, Hue(i / 90.0f));
        c.ui.DrawRect(x + w * i / 90, y + 36, w / 90 + 1, 24, Hue(h, i / 90.0f));
    }
    c.ui.DrawCircle(x + w * h, y + 12, 8, {1, 1, 1, 1});
    c.ui.DrawCircle(x + w * s, y + 48, 8, {1, 1, 1, 1});
    c.ui.DrawShadow(x, y + 80, w, 70, 14, 30, 0, 6, Fade(Hue(h, s), 0.6f));
    c.ui.DrawRoundedRect(x, y + 80, w, 70, 14, Hue(h, s));
}

inline void Checklist(Ctx& c, float x, float y, float w) {
    static const char* t[4] = {"Design", "Build", "Test", "Ship"};
    static bool on[4]; static float k[4];
    int done = 0;
    for (int i = 0; i < 4; ++i) {
        float ry = y + i * 34;
        if (c.Click(x, ry, w, 30)) on[i] = !on[i];
        done += on[i];
        Ease(k[i], on[i], c.dt);
        c.ui.DrawRoundedRect(x, ry + 3, 22, 22, 6, LerpColor(c.pal.surface_alt, c.pal.success, k[i]));
        float a = std::min(1.0f, k[i] * 2), b = std::max(0.0f, k[i] * 2 - 1);
        if (a > 0.05f) c.Line(x + 5, ry + 14, x + 5 + 4 * a, ry + 14 + 4 * a, 2.5f, {1, 1, 1, 1});
        if (b > 0.05f) c.Line(x + 9, ry + 18, x + 9 + 8 * b, ry + 18 - 8 * b, 2.5f, {1, 1, 1, 1});
        c.Text(x + 34, ry + 7, t[i], LerpColor(c.pal.text_primary, c.pal.text_faint, k[i]), type::kBody);
        c.ui.DrawRect(x + 34, ry + 15, c.ui.MeasureText(t[i], type::kBody) * k[i], 1.5f, c.pal.text_faint);
    }
    c.ui.DrawRoundedRect(x, y + 146, w, 8, 4, c.pal.surface_alt);
    if (done) c.ui.DrawRoundedRect(x, y + 146, w * done / 4, 8, 4, c.pal.success);
}

inline void SpringTrail(Ctx& c, float x, float y, float w) {
    static float px[14], py[14], vx, vy;
    bool over = c.Over(x, y, w, 170);
    float tx = over ? c.in.mouse_x - x : w / 2 + std::cos(c.t * 2) * w * 0.35f;
    float ty = over ? c.in.mouse_y - y : 85 + std::sin(c.t * 3) * 55;
    float dt = std::min(c.dt, 0.033f);
    vx += ((tx - px[0]) * 180 - vx * 12) * dt; vy += ((ty - py[0]) * 180 - vy * 12) * dt;
    px[0] += vx * dt; py[0] += vy * dt;
    for (int i = 1; i < 14; ++i) { Ease(px[i], px[i - 1], c.dt, 22); Ease(py[i], py[i - 1], c.dt, 22); }
    for (int i = 13; i >= 0; --i) c.ui.DrawCircle(x + px[i], y + py[i], 15 - i, Fade(Hue(i / 20.0f + 0.55f), 1 - i * 0.05f));
}

inline void Constellation(Ctx& c, float x, float y, float w) {
    float px[28], py[28];
    for (int i = 0; i < 28; ++i) {
        px[i] = x + (0.5f + 0.48f * std::sin(c.t * (0.2f + Rand(i) * 0.4f) + i)) * w;
        py[i] = y + 85 + 80 * std::sin(c.t * (0.2f + Rand(i + 40) * 0.4f) + i * 2.3f);
        float dx = c.in.mouse_x - px[i], dy = c.in.mouse_y - py[i], d = std::hypot(dx, dy);
        if (d < 80) { px[i] -= dx * (80 - d) / 90; py[i] -= dy * (80 - d) / 90; }
    }
    for (int i = 0; i < 28; ++i) {
        for (int j = 0; j < i; ++j) {
            float d = std::hypot(px[i] - px[j], py[i] - py[j]);
            if (d < 70) c.Line(px[i], py[i], px[j], py[j], 1.2f, Fade(c.pal.accent, 1 - d / 70));
        }
        c.ui.DrawCircle(px[i], py[i], 3, c.pal.text_primary);
    }
}

inline void Balls(Ctx& c, float x, float y, float w) {
    struct B { float x, y, vx, vy; };
    static std::vector<B> balls = {{40, 20, 90, 0}, {200, 60, -60, 0}};
    c.ui.DrawRoundedRect(x, y, w, 170, 10, c.pal.surface_alt);
    if (c.Click(x, y, w, 170)) {
        if (balls.size() >= 24) balls.erase(balls.begin());
        balls.push_back({c.in.mouse_x - x, c.in.mouse_y - y, (Rand(int(c.t * 100)) - 0.5f) * 300, -100});
    }
    float dt = std::min(c.dt, 0.033f);
    int i = 0;
    for (B& b : balls) {
        b.vy += 700 * dt; b.x += b.vx * dt; b.y += b.vy * dt;
        if (b.x < 10 || b.x > w - 10) { b.vx = -b.vx; b.x = std::clamp(b.x, 10.0f, w - 10); }
        if (b.y > 160) { b.y = 160; b.vy = b.vy > -60 ? -420.0f : -b.vy * 0.86f; }
        c.ui.DrawCircle(x + b.x, y + b.y, 10, Hue(++i * 0.13f));
    }
    c.Text(x + 10, y + 8, "Click to drop a ball", c.pal.text_muted);
}

inline void DotWave(Ctx& c, float x, float y, float w) {
    static float cx = 0, cy = 0, born = -10;
    if (c.Click(x, y, w, 170)) { cx = c.in.mouse_x; cy = c.in.mouse_y; born = c.t; }
    for (int i = 0; i < 20; ++i)
        for (int j = 0; j < 9; ++j) {
            float px = x + (i + 0.5f) * w / 20, py = y + 8 + j * 19;
            float age = c.t - born, d = std::hypot(px - cx, py - cy);
            float hit = std::max(0.0f, 1 - std::fabs(d - age * 260) / 40) * std::max(0.0f, 1 - age / 1.5f);
            float idle = 0.5f + 0.5f * std::sin(c.t * 2 - i * 0.4f - j * 0.3f);
            c.ui.DrawCircle(px, py, 2 + idle * 2 + hit * 7, LerpColor(c.pal.border, c.pal.accent, std::max(idle * 0.6f, hit)));
        }
}

inline void HoldConfirm(Ctx& c, float x, float y, float w) {
    static float k; static float done;
    bool held = c.in.mouse_down && c.Over(x, y + 50, w, 52) && done <= 0;
    k = std::clamp(k + c.dt * (held ? 0.8f : -2.0f), 0.0f, 1.0f);
    if (k >= 1) { done = 2; k = 0; }
    done -= c.dt;
    c.ui.DrawRoundedRect(x, y + 50, w, 52, 12, done > 0 ? c.pal.success : c.pal.danger_soft);
    c.ui.PushScissor(x, y + 50, w * k, 52);
    c.ui.DrawRoundedRect(x, y + 50, w, 52, 12, c.pal.danger);
    c.ui.PopScissor();
    c.Text(x + w / 2 - 50, y + 68, done > 0 ? "Deleted" : "Hold to delete", c.pal.text_primary, type::kBody);
}

inline void Modal(Ctx& c, float x, float y, float w) {
    static bool open; static float k;
    if (!open && c.Button(911003, x + w / 2 - 70, y + 70, 140, "Open dialog", true)) open = true;
    Ease(k, open, c.dt, 16);
    if (k < 0.02f) return;
    c.ui.DrawRoundedRect(x, y, w, 176, 12, Fade(c.pal.shadow, k));
    float bw = (w - 60) * (0.85f + 0.15f * k), bx = x + (w - bw) / 2, by = y + 30 + 20 * (1 - k);
    c.ui.DrawShadow(bx, by, bw, 116, 14, 24, 0, 8, Fade(c.pal.shadow, k));
    c.ui.DrawRoundedRect(bx, by, bw, 116, 14, Fade(c.pal.surface_hover, k));
    c.Text(bx + 16, by + 18, "Publish this build?", Fade(c.pal.text_primary, k), type::kMd);
    bool no = c.Button(911004, bx + 16, by + 66, bw / 2 - 22, "Cancel", false);
    bool yes = c.Button(911005, bx + bw / 2 + 6, by + 66, bw / 2 - 22, "Publish", true);
    if (open && k > 0.6f && (no || yes)) open = false;
}

inline void Upload(Ctx& c, float x, float y, float w) {
    static float p = -1;
    if (p < 0 && c.Button(911006, x, y + 120, w, "Start upload", true)) p = 0;
    if (p >= 0) { p += c.dt * 0.35f; if (p > 1.6f) p = -1; }
    float q = std::clamp(p, 0.0f, 1.0f);
    c.ui.DrawRoundedRect(x, y + 50, w, 14, 7, c.pal.surface_alt);
    if (q > 0.03f) {
        c.ui.PushScissor(x, y + 50, w * q, 14);
        c.ui.DrawRoundedRect(x, y + 50, w, 14, 7, q >= 1 ? c.pal.success : c.pal.accent);
        for (float s = std::fmod(c.t * 40, 24.0f) - 24; s < w; s += 24) c.Line(x + s, y + 64, x + s + 10, y + 50, 5, Fade({1, 1, 1, 1}, 0.12f));
        c.ui.PopScissor();
    }
    c.Text(x, y + 24, q >= 1 ? "Upload complete" : p < 0 ? "report.pdf" : "Uploading " + std::to_string(int(q * 100)) + "%", c.pal.text_primary, type::kBody);
}

inline void MagnifyDock(Ctx& c, float x, float y, float w) {
    static float s[7];
    float step = w / 7;
    c.ui.DrawRoundedRect(x, y + 110, w, 40, 14, c.pal.surface_alt);
    for (int i = 0; i < 7; ++i) {
        float cx = x + step * (i + 0.5f);
        float near = c.Over(x, y + 60, w, 100) ? std::max(0.0f, 1 - std::fabs(c.in.mouse_x - cx) / (step * 2)) : 0;
        float z = 30 + 30 * Ease(s[i], near, c.dt);
        c.ui.DrawShadow(cx - z / 2, y + 142 - z, z, z, z * 0.28f, 10, 0, 4, c.pal.shadow);
        c.ui.DrawRoundedRect(cx - z / 2, y + 142 - z, z, z, z * 0.28f, Hue(i / 7.0f, 0.6f));
    }
}

inline void RadialMenu(Ctx& c, float x, float y, float w) {
    static bool open; static float k; static std::string last = "Tap the button";
    static const char* n[6] = {"Cut", "Copy", "Paste", "Link", "Pin", "Bin"};
    Ease(k, open, c.dt, 12);
    float cx = x + w / 2, cy = y + 88;
    for (int i = 0; i < 6; ++i) {
        float a = i * kPi / 3 - kPi / 2 + (1 - k) * 2;
        float px = cx + std::cos(a) * 66 * k, py = cy + std::sin(a) * 66 * k;
        bool over = open && c.Over(px - 20, py - 20, 40, 40);
        if (k < 0.05f) continue;
        c.ui.DrawCircle(px, py, over ? 23.0f : 19.0f, Fade(over ? c.pal.accent : c.pal.surface_hover, k));
        c.Text(px - c.ui.MeasureText(n[i], type::kXs) / 2, py - 6, n[i], Fade(c.pal.text_primary, k), type::kXs);
        if (over && c.in.clicked) { last = std::string("Chose ") + n[i]; open = false; }
    }
    c.ui.DrawCircle(cx, cy, 24, c.pal.accent);
    float r = k * kPi / 4;
    for (int i = 0; i < 2; ++i) {
        float a = r + i * kPi / 2;
        c.Line(cx - 9 * std::cos(a), cy - 9 * std::sin(a), cx + 9 * std::cos(a), cy + 9 * std::sin(a), 3, {1, 1, 1, 1});
    }
    if (c.Click(cx - 24, cy - 24, 48, 48)) open = !open;
    c.Text(x, y, last, c.pal.text_muted);
}

inline void Reorder(Ctx& c, float x, float y, float w) {
    static std::vector<int> order = {0, 1, 2, 3}; static float pos[4] = {0, 42, 84, 126}; static int held = -1;
    static const char* n[4] = {"Renderer", "Docking", "Themes", "Animation"};
    if (!c.in.mouse_down) held = -1;
    for (int slot = 0; slot < 4; ++slot)
        if (c.in.pressed && c.Over(x, y + slot * 42, w, 36)) held = order[slot];
    if (held >= 0) {
        int to = std::clamp(int((c.in.mouse_y - y) / 42), 0, 3);
        order.erase(std::find(order.begin(), order.end(), held));
        order.insert(order.begin() + to, held);
    }
    auto row = [&](int id, float ry, bool up) {
        if (up) c.ui.DrawShadow(x, ry, w, 36, 9, 18, 0, 8, c.pal.shadow);
        c.ui.DrawRoundedRect(x, ry, w, 36, 9, up ? c.pal.surface_hover : c.pal.surface_alt);
        c.ui.DrawRoundedRect(x + 10, ry + 10, 4, 16, 2, Hue(id * 0.22f));
        c.Text(x + 26, ry + 10, n[id], c.pal.text_primary);
    };
    for (int slot = 0; slot < 4; ++slot) { int id = order[slot]; Ease(pos[id], slot * 42.0f, c.dt); if (id != held) row(id, y + pos[id], false); }
    if (held >= 0) row(held, std::clamp(c.in.mouse_y - 18, y, y + 126), true);
}

inline void Donut(Ctx& c, float x, float y, float) {
    static const float v[4] = {0.4f, 0.27f, 0.2f, 0.13f}; static const char* n[4] = {"UI", "GPU", "Audio", "Other"};
    static float grow, pop[4];
    Ease(grow, 1, c.dt, 2.5f);
    if (c.Click(x, y, 170, 170)) grow = 0;
    float cx = x + 85, cy = y + 85, a = -kPi / 2;
    float d = std::hypot(c.in.mouse_x - cx, c.in.mouse_y - cy), m = std::atan2(c.in.mouse_y - cy, c.in.mouse_x - cx);
    if (m < -kPi / 2) m += 2 * kPi;
    for (int i = 0; i < 4; ++i) {
        float b = a + v[i] * 2 * kPi;
        bool over = (d > 40 && d < 80 && m >= a && m < b) || c.Over(x + 200, y + 40 + i * 26, 100, 24);
        float p = Ease(pop[i], over, c.dt);
        c.Arc(cx, cy, 48 - p * 3, 70 + p * 8, Hue(0.55f + i * 0.12f), a, a + (b - a) * grow, 0);
        c.Text(x + 200, y + 44 + i * 26, std::string(n[i]) + "  " + std::to_string(int(v[i] * 100 + 0.5f)) + "%", over ? c.pal.text_primary : c.pal.text_muted);
        a = b;
    }
}

inline void LiveChart(Ctx& c, float x, float y, float w) {
    auto f = [](float t) { return 0.5f + 0.22f * std::sin(t * 1.7f) + 0.14f * std::sin(t * 4.3f) + 0.08f * std::sin(t * 9.1f); };
    for (int i = 0; i < 5; ++i) c.ui.DrawRect(x, y + i * 40, w, 1, c.pal.border_soft);
    for (int i = 0; i <= int(w); i += 3) {
        float v = f(c.t + i / 80.0f), py = y + 160 - v * 160;
        c.ui.DrawRect(x + i, py, 3, y + 160 - py, Fade(c.pal.accent, 0.12f));
        c.Line(x + i - 3, y + 160 - f(c.t + (i - 3) / 80.0f) * 160, x + i, py, 2.5f, c.pal.accent);
    }
    float px = std::clamp(c.in.mouse_x - x, 0.0f, w);
    if (!c.Over(x, y, w, 170)) px = w;
    float v = f(c.t + px / 80);
    c.ui.DrawRect(x + px, y, 1, 160, c.pal.text_faint);
    c.ui.DrawCircle(x + px, y + 160 - v * 160, 6, c.pal.text_primary);
    c.Text(x + std::min(px + 8, w - 40), y + 2, std::to_string(int(v * 100)) + " ms", c.pal.text_primary);
}

inline void Heat(Ctx& c, float x, float y, float w) {
    static int bump[140];
    float cw = w / 20;
    std::string tip = "Click a day to add activity";
    for (int i = 0; i < 140; ++i) {
        float px = x + (i / 7) * cw, py = y + (i % 7) * 20;
        int n = int(Rand(i + 3) * 5) + bump[i];
        bool over = c.Over(px, py, cw, 20);
        if (over && c.in.clicked) ++bump[i];
        if (over) tip = "Day " + std::to_string(i + 1) + ": " + std::to_string(n) + " commits";
        float in = std::clamp(std::fmod(c.t, 12.0f) * 3 - (i / 7) * 0.12f, 0.0f, 1.0f);
        float s = (over ? cw : cw - 3) * in;
        c.ui.DrawRoundedRect(px, py, s, over ? 20.0f : 17.0f, 4, LerpColor(c.pal.surface_alt, c.pal.success, std::min(n, 6) / 6.0f));
    }
    c.Text(x, y + 150, tip, c.pal.text_muted);
}

}  // namespace nt::gallery
