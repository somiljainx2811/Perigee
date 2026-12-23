// anim.h - tiny, dependency-free animation helpers used throughout
// the UI layer: eased scalar/color interpolation driven by a
// per-frame dt. Nothing here allocates or owns GPU state; it's pure
// arithmetic that widgets.h and app screens sprinkle on top of the
// static UiRenderer primitives to get hover-lifts, sliding
// indicators, theme fades, and entrance transitions without a real
// animation-timeline system.
//
// Usage pattern: give every animated *value* (a card's hover lift, a
// tab underline's x position, a theme's color set) a persistent
// struct instance that outlives one frame (stored in AppState or a
// widget's own state struct), call Set(target) when the target
// changes, and Update(dt) once per frame before reading .value.

#ifndef NOTES_UI_ANIM_H
#define NOTES_UI_ANIM_H

#include <algorithm>
#include <cmath>

#include "ui/ui_renderer.h"

namespace nt {

// A project-wide float pi constant, defined once here (not left to
// <cmath>'s M_PI) because M_PI is a non-standard extension that MSVC
// only exposes when _USE_MATH_DEFINES is defined before the *first*
// include of <cmath> anywhere in the translation unit - a fragile
// thing to depend on across multiple headers. Every file that needs
// pi includes anim.h (already a near-universal dependency here) and
// uses this instead.
constexpr float kPi = 3.14159265358979323846f;

// --- Easing curves ----------------------------------------------------
// Take/return 0..1. Used where a fixed-duration curve reads better
// than the exponential approach-to-target of AnimFloat below (e.g. a
// card's spawn-in scale, a button's press-bounce).

inline float EaseOutCubic(float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    float inv = 1.0f - t;
    return 1.0f - inv * inv * inv;
}

inline float EaseOutBack(float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    constexpr float kOvershoot = 1.70158f;
    float inv = t - 1.0f;
    return 1.0f + (kOvershoot + 1.0f) * inv * inv * inv + kOvershoot * inv * inv;
}

inline float EaseInOutQuad(float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    return t < 0.5f ? 2.0f * t * t : 1.0f - std::pow(-2.0f * t + 2.0f, 2.0f) * 0.5f;
}

// --- AnimFloat ----------------------------------------------------
// Exponential "approach the target" spring-lite: every Update(dt)
// closes a fraction of the remaining distance to `target`, scaled by
// `speed` (higher = snappier). Frame-rate independent because the
// closing fraction is computed from dt, not a fixed per-frame step.
struct AnimFloat {
    float value = 0.0f;
    float target = 0.0f;
    float speed = 14.0f;  // higher = snappier

    void SnapTo(float v) { value = target = v; }
    void Set(float t) { target = t; }

    void Update(float dt) {
        float k = 1.0f - std::exp(-speed * dt);
        value += (target - value) * k;
        if (std::fabs(target - value) < 0.0005f) value = target;
    }

    bool Settled() const { return std::fabs(target - value) < 0.001f; }
};

// --- AnimColor ----------------------------------------------------
// Same idea, per-channel, for smooth theme-swap fades and hover tints.
struct AnimColor {
    UiColor value{0, 0, 0, 1};
    UiColor target{0, 0, 0, 1};
    float speed = 10.0f;

    void SnapTo(UiColor c) { value = target = c; }
    void Set(UiColor c) { target = c; }

    void Update(float dt) {
        float k = 1.0f - std::exp(-speed * dt);
        value.r += (target.r - value.r) * k;
        value.g += (target.g - value.g) * k;
        value.b += (target.b - value.b) * k;
        value.a += (target.a - value.a) * k;
    }
};

inline UiColor LerpColor(const UiColor& a, const UiColor& b, float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    return UiColor{
        a.r + (b.r - a.r) * t,
        a.g + (b.g - a.g) * t,
        a.b + (b.b - a.b) * t,
        a.a + (b.a - a.a) * t,
    };
}

inline float Lerp(float a, float b, float t) { return a + (b - a) * t; }

}  // namespace nt

#endif  // NOTES_UI_ANIM_H
