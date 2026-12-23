// widgets.h - small reusable, stateful UI pieces built on UiRenderer +
// theme.h + anim.h: hover animation, a clipped scroll panel, buttons.
// State lives in structs the caller owns (no globals), so several
// instances never collide.

#ifndef NOTES_UI_WIDGETS_H
#define NOTES_UI_WIDGETS_H

#include <algorithm>
#include <string>
#include <unordered_map>

#include "ui/anim.h"
#include "ui/geom.h"
#include "ui/text_layout.h"
#include "ui/theme.h"
#include "ui/typography.h"
#include "ui/ui_renderer.h"

namespace nt::widgets {

// Eased 0..1 hover value per integer id. Call Track() once per
// interactive element per frame.
class HoverAnimator {
public:
    float Track(int id, bool hovered, float dt, float speed = 14.0f) {
        AnimFloat& a = state_[id];
        a.speed = speed;
        a.Set(hovered ? 1.0f : 0.0f);
        a.Update(dt);
        return EaseOutCubic(a.value);
    }

private:
    std::unordered_map<int, AnimFloat> state_;
};

// ---- ScrollPanel -----------------------------------------------------------
//   scroll.Begin(ui, state, x, y, w, h, input, wheel_dy);
//   ... draw content at y - state.offset.value ...
//   scroll.End(ui, state, total_content_height, dt);
// Clipping is a real GPU scissor.
struct ScrollState {
    AnimFloat offset{0, 0, 20.0f};
    float content_height = 0.0f;
    float viewport_height = 0.0f;

    float MaxOffset() const { return std::max(0.0f, content_height - viewport_height); }
    bool NearBottom(float slack = 24.0f) const { return offset.target >= MaxOffset() - slack; }
    void ScrollToBottom(bool snap = false) {
        offset.target = MaxOffset();
        if (snap) offset.value = offset.target;
    }
};

class ScrollPanel {
public:
    void Begin(UiRenderer& ui, ScrollState& s, float x, float y, float w, float h, const UiInput& input,
               double wheel_dy) {
        x_ = x; y_ = y; w_ = w; h_ = h;
        s.viewport_height = h;
        float max_offset = s.MaxOffset();
        if (PointInRect(input.mouse_x, input.mouse_y, x, y, w, h) && wheel_dy != 0.0) {
            s.offset.target = s.offset.target - static_cast<float>(wheel_dy) * 56.0f;
        }
        s.offset.target = std::clamp(s.offset.target, 0.0f, max_offset);
        s.offset.value = std::clamp(s.offset.value, 0.0f, max_offset);
        ui.PushScissor(x, y, w, h);
    }

    void End(UiRenderer& ui, const theme::Palette& pal, ScrollState& s, float content_height, float dt) {
        s.content_height = content_height;
        s.offset.Update(dt);
        ui.PopScissor();

        if (content_height > h_ + 0.5f) {
            float ratio = h_ / content_height;
            float thumb_h = std::max(28.0f, h_ * ratio);
            float range = content_height - h_;
            float t = range > 0.0f ? std::clamp(s.offset.value / range, 0.0f, 1.0f) : 0.0f;
            float thumb_y = y_ + t * (h_ - thumb_h);
            UiColor c = pal.text_faint;
            c.a = 0.45f;
            ui.DrawRoundedRect(x_ + w_ - 6.0f, thumb_y, 4.0f, thumb_h, 2.0f, c);
        }
    }

private:
    float x_ = 0, y_ = 0, w_ = 0, h_ = 0;
};

// ---- Buttons ---------------------------------------------------------------------
enum class ButtonStyle { Primary, Secondary, Ghost, Danger };

struct ButtonSpec {
    int id = 0;
    float x = 0, y = 0, w = 0, h = 32;
    std::string label;
    ButtonStyle style = ButtonStyle::Secondary;
    bool enabled = true;
    float size = type::kSm;
    Face face = Face::Bold;
    float radius = 8.0f;
    bool align_left = false;  // left-align the label (with `left_pad`) instead of centering
    float left_pad = 14.0f;
};

// Draws the button and returns true on the frame it is clicked.
inline bool DrawButton(UiRenderer& ui, HoverAnimator& hover, const theme::Palette& pal, const ButtonSpec& b,
                       const UiInput& input, float dt) {
    bool hovered = b.enabled && PointInRect(input.mouse_x, input.mouse_y, b.x, b.y, b.w, b.h);
    float t = hover.Track(b.id, hovered, dt);

    UiColor fill{0, 0, 0, 0}, text = pal.text_primary, border{0, 0, 0, 0};
    switch (b.style) {
        case ButtonStyle::Primary:
            fill = LerpColor(pal.accent, pal.accent_hover, t);
            text = pal.on_accent;
            break;
        case ButtonStyle::Secondary:
            fill = LerpColor(pal.surface, pal.surface_hover, t);
            border = LerpColor(pal.border_soft, pal.border, t);
            break;
        case ButtonStyle::Ghost:
            fill = LerpColor(UiColor{pal.surface_hover.r, pal.surface_hover.g, pal.surface_hover.b, 0.0f},
                             pal.surface_hover, t);
            text = LerpColor(pal.text_muted, pal.text_primary, t);
            break;
        case ButtonStyle::Danger:
            fill = LerpColor(pal.danger_soft, UiColor{pal.danger.r, pal.danger.g, pal.danger.b, 0.28f}, t);
            text = pal.danger;
            break;
    }
    if (!b.enabled) {
        fill.a *= 0.45f;
        text = pal.text_faint;
        border.a *= 0.5f;
    }

    if (fill.a > 0.001f) ui.DrawRoundedRect(b.x, b.y, b.w, b.h, b.radius, fill);
    if (border.a > 0.001f) ui.DrawRoundedRectOutline(b.x, b.y, b.w, b.h, b.radius, 1.0f, border);

    float tw = ui.MeasureText(b.label, b.size, b.face);
    float tx = b.align_left ? b.x + b.left_pad : b.x + (b.w - tw) * 0.5f;
    ui.DrawText(tx, b.y + (b.h - b.size) * 0.5f, b.label, text, b.size, b.face);

    return hovered && input.clicked;
}

// A small rounded label (status chips, counts).
inline void DrawPill(UiRenderer& ui, float x, float y, float h, const std::string& label, UiColor fill,
                     UiColor text, float size = type::kXs, Face face = Face::Bold, float pad = 8.0f) {
    float w = ui.MeasureText(label, size, face) + pad * 2.0f;
    ui.DrawRoundedRect(x, y, w, h, h * 0.5f, fill);
    ui.DrawText(x + pad, y + (h - size) * 0.5f, label, text, size, face);
}

}  // namespace nt::widgets

#endif  // NOTES_UI_WIDGETS_H
