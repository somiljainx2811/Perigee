// theme.h - the app's entire color system in one place: a `Palette`
// of semantic slots (not "blue600" - "accent", "danger", "surface"),
// a Dark and a Light instance of it, and a `ThemeState` that animates
// between them instead of hard-cutting.
//
// Every widget and screen reads colors from a `const Palette&` and
// never hardcodes one, so reskinning the app means editing Dark() /
// Light() here.

#ifndef NOTES_UI_THEME_H
#define NOTES_UI_THEME_H

#include <cstddef>

#include "ui/anim.h"
#include "ui/ui_renderer.h"

namespace nt::theme {

// Plain struct of UiColor only - ThemeState relies on that to blend
// the whole palette as one block (see the static_assert below).
struct Palette {
    UiColor bg;             // window / main column background
    UiColor sidebar;        // left panel
    UiColor surface;        // cards, composer, note cards
    UiColor surface_alt;    // nested/secondary fills (chips, track)
    UiColor surface_hover;  // hovered surface
    UiColor border;         // visible borders (focus-adjacent, buttons)
    UiColor border_soft;    // hairline separators
    UiColor accent;         // primary action / user message fill
    UiColor accent_hover;
    UiColor accent_soft;    // accent wash (selection, active row)
    UiColor accent_text;    // accent used as text on bg/surface
    UiColor on_accent;      // text drawn on top of `accent`
    UiColor success;
    UiColor warning;
    UiColor danger;
    UiColor danger_soft;
    UiColor text_primary;
    UiColor text_muted;
    UiColor text_faint;
    UiColor shadow;         // drop-shadow tint
};

static_assert(sizeof(Palette) % sizeof(UiColor) == 0, "Palette must contain only UiColor members");

inline const Palette& Dark() {
    static const Palette p{
        /*bg*/            {0.059f, 0.063f, 0.078f, 1.0f},
        /*sidebar*/       {0.075f, 0.078f, 0.098f, 1.0f},
        /*surface*/       {0.102f, 0.110f, 0.137f, 1.0f},
        /*surface_alt*/   {0.133f, 0.141f, 0.176f, 1.0f},
        /*surface_hover*/ {0.157f, 0.169f, 0.208f, 1.0f},
        /*border*/        {0.220f, 0.235f, 0.290f, 1.0f},
        /*border_soft*/   {0.153f, 0.165f, 0.204f, 1.0f},
        /*accent*/        {0.329f, 0.408f, 0.941f, 1.0f},
        /*accent_hover*/  {0.400f, 0.475f, 0.973f, 1.0f},
        /*accent_soft*/   {0.329f, 0.408f, 0.941f, 0.18f},
        /*accent_text*/   {0.557f, 0.639f, 1.000f, 1.0f},
        /*on_accent*/     {1.000f, 1.000f, 1.000f, 1.0f},
        /*success*/       {0.243f, 0.839f, 0.549f, 1.0f},
        /*warning*/       {0.961f, 0.647f, 0.145f, 1.0f},
        /*danger*/        {0.961f, 0.376f, 0.420f, 1.0f},
        /*danger_soft*/   {0.961f, 0.376f, 0.420f, 0.14f},
        /*text_primary*/  {0.925f, 0.933f, 0.957f, 1.0f},
        /*text_muted*/    {0.627f, 0.647f, 0.710f, 1.0f},
        /*text_faint*/    {0.420f, 0.439f, 0.510f, 1.0f},
        /*shadow*/        {0.0f, 0.0f, 0.0f, 0.45f},
    };
    return p;
}

inline const Palette& Light() {
    static const Palette p{
        /*bg*/            {0.965f, 0.969f, 0.980f, 1.0f},
        /*sidebar*/       {0.933f, 0.941f, 0.961f, 1.0f},
        /*surface*/       {1.000f, 1.000f, 1.000f, 1.0f},
        /*surface_alt*/   {0.945f, 0.953f, 0.972f, 1.0f},
        /*surface_hover*/ {0.910f, 0.922f, 0.953f, 1.0f},
        /*border*/        {0.835f, 0.851f, 0.894f, 1.0f},
        /*border_soft*/   {0.894f, 0.906f, 0.937f, 1.0f},
        /*accent*/        {0.259f, 0.337f, 0.878f, 1.0f},
        /*accent_hover*/  {0.200f, 0.278f, 0.820f, 1.0f},
        /*accent_soft*/   {0.259f, 0.337f, 0.878f, 0.12f},
        /*accent_text*/   {0.200f, 0.278f, 0.788f, 1.0f},
        /*on_accent*/     {1.000f, 1.000f, 1.000f, 1.0f},
        /*success*/       {0.098f, 0.600f, 0.380f, 1.0f},
        /*warning*/       {0.780f, 0.490f, 0.020f, 1.0f},
        /*danger*/        {0.839f, 0.196f, 0.255f, 1.0f},
        /*danger_soft*/   {0.839f, 0.196f, 0.255f, 0.10f},
        /*text_primary*/  {0.094f, 0.106f, 0.141f, 1.0f},
        /*text_muted*/    {0.357f, 0.380f, 0.455f, 1.0f},
        /*text_faint*/    {0.553f, 0.576f, 0.651f, 1.0f},
        /*shadow*/        {0.110f, 0.130f, 0.220f, 0.16f},
    };
    return p;
}

enum class Mode { Dark, Light };

// Owns the "current" interpolated palette plus the animated fade
// toward whichever Mode was last requested. Screens read
// Current() every frame; nothing needs to know a transition is in
// flight.
class ThemeState {
public:
    ThemeState() : from_(Dark()), to_(Dark()), current_(Dark()) { t_.SnapTo(1.0f); }

    Mode mode() const { return mode_; }

    void Toggle() { SetMode(mode_ == Mode::Dark ? Mode::Light : Mode::Dark); }

    // `animate` = false snaps immediately (used when restoring the
    // saved theme at startup so there's no fade on the first frame).
    void SetMode(Mode m, bool animate = true) {
        if (m == mode_ && t_.Settled()) return;
        mode_ = m;
        from_ = current_;
        to_ = (m == Mode::Dark) ? Dark() : Light();
        if (!animate) {
            current_ = to_;
            t_.SnapTo(1.0f);
            return;
        }
        t_.value = 0.0f;
        t_.target = 1.0f;
    }

    void Update(float dt) {
        if (t_.Settled()) return;
        t_.Update(dt);
        float e = EaseInOutQuad(t_.value);
        constexpr size_t kCount = sizeof(Palette) / sizeof(UiColor);
        const UiColor* a = reinterpret_cast<const UiColor*>(&from_);
        const UiColor* b = reinterpret_cast<const UiColor*>(&to_);
        UiColor* out = reinterpret_cast<UiColor*>(&current_);
        for (size_t i = 0; i < kCount; ++i) out[i] = LerpColor(a[i], b[i], e);
    }

    const Palette& Current() const { return current_; }

private:
    Mode mode_ = Mode::Dark;
    Palette from_;
    Palette to_;
    Palette current_;
    AnimFloat t_{1.0f, 1.0f, 8.0f};
};

}  // namespace nt::theme

#endif  // NOTES_UI_THEME_H
