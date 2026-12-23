// text_layout.h - UTF-8 helpers and plain-text wrapping used by the single-line/multi-line
// text fields (text_input.h). The rich note editor has its own layout (notes/editor.cpp).
//
// Everything here is pure computation on top of UiRenderer::MeasureText:
// it produces line/run descriptions in logical pixels; actually
// drawing them is left to the caller (which knows the palette).

#ifndef NOTES_UI_TEXT_LAYOUT_H
#define NOTES_UI_TEXT_LAYOUT_H

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "ui/typography.h"
#include "ui/ui_renderer.h"

namespace nt::text {

// ---- UTF-8 helpers ----------------------------------------------------

inline bool IsContinuationByte(unsigned char c) { return (c & 0xC0) == 0x80; }

// Byte offset just past the codepoint that starts at `pos`.
inline size_t NextBoundary(const std::string& s, size_t pos) {
    if (pos >= s.size()) return s.size();
    ++pos;
    while (pos < s.size() && IsContinuationByte(static_cast<unsigned char>(s[pos]))) ++pos;
    return pos;
}

// Byte offset of the start of the codepoint that ends at `pos`.
inline size_t PrevBoundary(const std::string& s, size_t pos) {
    if (pos == 0) return 0;
    --pos;
    while (pos > 0 && IsContinuationByte(static_cast<unsigned char>(s[pos]))) --pos;
    return pos;
}

inline void AppendUtf8(uint32_t cp, std::string& out) {
    if (cp < 0x80) {
        out.push_back(static_cast<char>(cp));
    } else if (cp < 0x800) {
        out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp < 0x10000) {
        out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
        out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    }
}

// Decodes the codepoint starting at byte `pos` (assumed valid UTF-8; a
// malformed byte decodes as U+FFFD) and reports its length in bytes.
inline uint32_t CodepointAt(const std::string& s, size_t pos, size_t* len = nullptr) {
    unsigned char c = static_cast<unsigned char>(s[pos]);
    size_t n = 1;
    uint32_t cp = c;
    if (c >= 0xF0) { n = 4; cp = c & 0x07; }
    else if (c >= 0xE0) { n = 3; cp = c & 0x0F; }
    else if (c >= 0xC0) { n = 2; cp = c & 0x1F; }
    else if (c >= 0x80) { cp = 0xFFFD; }
    if (n > 1) {
        if (pos + n > s.size()) { if (len) *len = 1; return 0xFFFD; }
        for (size_t i = 1; i < n; ++i) cp = (cp << 6) | (static_cast<unsigned char>(s[pos + i]) & 0x3F);
    }
    if (len) *len = n;
    return cp;
}

// Scripts written without spaces between words (Chinese, Japanese): a
// line may break between any two of these characters.
inline bool IsCjk(uint32_t cp) {
    return (cp >= 0x2E80 && cp <= 0x9FFF) || (cp >= 0xA960 && cp <= 0xA97F) || (cp >= 0xF900 && cp <= 0xFAFF) ||
           (cp >= 0xFE30 && cp <= 0xFE4F) || (cp >= 0xFF00 && cp <= 0xFFEF) || (cp >= 0x20000 && cp <= 0x2FA1F);
}

// Punctuation that must not start a line (closing brackets, 。、, etc.).
inline bool IsLineStartForbidden(uint32_t cp) {
    switch (cp) {
        case 0x3001: case 0x3002: case 0xFF0C: case 0xFF0E: case 0xFF01: case 0xFF1F: case 0xFF1A: case 0xFF1B:
        case 0x300D: case 0x300F: case 0xFF09: case 0x3011: case 0x30FC: case 0x2026:
            return true;
        default:
            return false;
    }
}

// Returns `s` shortened with an ellipsis so it fits in `max_width`.
inline std::string Ellipsize(const UiRenderer& ui, const std::string& s, float max_width, float size,
                             Face face = Face::Regular) {
    if (ui.MeasureText(s, size, face) <= max_width) return s;
    const std::string dots = "\xE2\x80\xA6";  // …
    const float dots_w = ui.MeasureText(dots, size, face);
    std::string out;
    size_t pos = 0;
    while (pos < s.size()) {
        size_t next = NextBoundary(s, pos);
        std::string candidate = out + s.substr(pos, next - pos);
        if (ui.MeasureText(candidate, size, face) + dots_w > max_width) break;
        out = candidate;
        pos = next;
    }
    return out + dots;
}

// ---- Plain wrapping (composer) -----------------------------------------

// One visual line of a wrapped buffer: bytes [start, end) of the
// source. Lines tile the buffer: a line's text is followed either by a
// hard '\n' (consumed - the next line starts after it) or directly by
// the next line (soft wrap; the break happens after a space, which
// stays at the end of its line). `end` excludes the '\n'.
struct LineSpan {
    size_t start = 0;
    size_t end = 0;
};

inline std::vector<LineSpan> WrapPlain(const UiRenderer& ui, const std::string& s, float max_width, float size,
                                       Face face = Face::Regular) {
    std::vector<LineSpan> lines;
    const size_t n = s.size();
    size_t line_start = 0;
    float line_w = 0.0f;
    size_t i = 0;

    auto close_line = [&](size_t end, size_t next_start) {
        lines.push_back({line_start, end});
        line_start = next_start;
        line_w = 0.0f;
    };

    while (i < n) {
        if (s[i] == '\n') {
            close_line(i, i + 1);
            ++i;
            continue;
        }
        // One word = a run of non-space characters, plus trailing spaces.
        // In CJK text every character is its own word (no spaces exist
        // to break at), glued to any punctuation that can't start a line.
        size_t j = i;
        if (IsCjk(CodepointAt(s, i))) {
            j = NextBoundary(s, i);
            while (j < n && IsLineStartForbidden(CodepointAt(s, j))) j = NextBoundary(s, j);
        } else {
            while (j < n && s[j] != ' ' && s[j] != '\n') {
                if (IsCjk(CodepointAt(s, j))) break;  // a CJK character ends a Latin word
                j = NextBoundary(s, j);
            }
        }
        size_t k = j;
        while (k < n && s[k] == ' ') ++k;

        float word_w = ui.MeasureText(s.substr(i, j - i), size, face);
        if (line_w + word_w > max_width && line_w > 0.0f) {
            close_line(i, i);
        }
        if (word_w > max_width) {
            // A single word wider than the line: split it by characters.
            size_t p = i;
            while (p < j) {
                size_t q = NextBoundary(s, p);
                float cw = ui.MeasureText(s.substr(p, q - p), size, face);
                if (line_w + cw > max_width && line_w > 0.0f) close_line(p, p);
                line_w += cw;
                p = q;
            }
            line_w += ui.MeasureText(s.substr(j, k - j), size, face);
        } else {
            line_w += ui.MeasureText(s.substr(i, k - i), size, face);
        }
        i = k;
    }
    lines.push_back({line_start, n});
    return lines;
}

// The line containing byte offset `offset`.
inline size_t LineIndexForOffset(const std::vector<LineSpan>& lines, size_t offset) {
    size_t idx = 0;
    for (size_t i = 0; i < lines.size(); ++i) {
        if (lines[i].start <= offset) idx = i;
        else break;
    }
    return idx;
}

// The byte offset on `line` whose left edge is closest to x.
inline size_t OffsetAtX(const UiRenderer& ui, const std::string& s, const LineSpan& line, float x, float size,
                        Face face = Face::Regular) {
    size_t best = line.start;
    float best_dist = std::fabs(x);
    size_t pos = line.start;
    while (pos < line.end) {
        size_t next = NextBoundary(s, pos);
        float w = ui.MeasureText(s.substr(line.start, next - line.start), size, face);
        float dist = std::fabs(x - w);
        if (dist < best_dist) {
            best_dist = dist;
            best = next;
        }
        pos = next;
    }
    return best;
}

}  // namespace nt::text

#endif  // NOTES_UI_TEXT_LAYOUT_H
