// typography.h - the app's type system: three font faces and a small
// fixed scale of sizes. Sizes are *logical* pixels (CSS-style em
// size); UiRenderer bakes every (face, size) pair below into its glyph
// atlas at startup, multiplied by the display's scale factor, so text
// is rendered 1:1 from the atlas (crisp) instead of being scaled.
//
// Only use the named sizes - asking for an unbaked size still works
// (the nearest baked size is scaled), but it will look softer.

#ifndef NOTES_UI_TYPOGRAPHY_H
#define NOTES_UI_TYPOGRAPHY_H

#include <algorithm>
#include <string>
#include <vector>

namespace nt {

enum class Face {
    Regular,  // Inter Regular  - body text
    Bold,     // Inter SemiBold - headings, labels, emphasis
    Mono,     // JetBrains Mono - code
};

namespace type {
constexpr float kXs = 11.0f;    // captions, section labels, shortcut hints
constexpr float kSm = 12.5f;    // secondary text, buttons, chips
constexpr float kBody = 15.0f;  // chat text
constexpr float kMd = 17.0f;    // panel headings
constexpr float kLg = 22.0f;    // stat values
constexpr float kXl = 28.0f;    // empty-state title

// Line height multiplier for multi-line body text.
constexpr float kLineHeight = 1.5f;

// Every size that is baked into the glyph atlas (see UiRenderer). The note editor only ever uses sizes
// from kEditorLadder, so its text is always pixel-sharp; the font-size buttons step along that ladder.
// Sizes from kBasicFrom up are baked with a reduced character set (Latin only) to keep the atlas small.
constexpr float kBasicFrom = 18.0f;
inline const std::vector<float>& EditorLadder() {
    static const std::vector<float> v = {11.0f, 12.0f, 14.0f, 16.0f, 18.0f, 20.0f, 24.0f, 28.0f, 32.0f, 40.0f, 48.0f};
    return v;
}
inline std::vector<float> TextSizes() {
    std::vector<float> v = EditorLadder();
    for (float extra : {kXs, kSm, kBody, kMd, kLg}) v.push_back(extra);
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
    return v;
}
inline std::vector<float> MonoSizes() { return {kXs, kSm, 14.0f, 16.0f, 18.0f, 20.0f, 24.0f}; }
}  // namespace type

// Where to find each face. Paths are resolved relative to the
// executable's directory (see main.cpp); on Linux a missing file is
// searched for in the system font directories before giving up.
struct FontPaths {
    std::string regular = "src/assets/fonts/Inter-Regular.ttf";
    std::string bold = "src/assets/fonts/Inter-SemiBold.ttf";
    std::string mono = "src/assets/fonts/JetBrainsMono-Regular.ttf";
    // CJK fallbacks (used only for characters Inter doesn't have):
    // Japanese kana + shared Han characters, and Simplified Chinese.
    // Glyphs are rasterized on demand, so any character works.
    std::string cjk_jp = "src/assets/fonts/NotoSansJP-Regular.ttf";
    std::string cjk_sc = "src/assets/fonts/NotoSansSC-Regular.ttf";
};

}  // namespace nt

#endif  // NOTES_UI_TYPOGRAPHY_H
