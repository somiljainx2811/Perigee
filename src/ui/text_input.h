// text_input.h - a real multi-line text editor for the composer:
// UTF-8 aware caret movement, selection (Shift+arrows, Ctrl+A, mouse
// drag), word-wise movement/deletion, paste, soft wrapping, and a
// scroll region that keeps the caret visible.
//
// TextEditSession is the pure editing state (no rendering). It is fed
// by main.cpp's key/char callbacks. DrawTextArea() renders it and
// handles the parts that need the wrapped layout (mouse placement,
// Up/Down movement, scrolling).
//
// Not implemented: undo/redo, IME composition, right-to-left text.

#ifndef NOTES_UI_TEXT_INPUT_H
#define NOTES_UI_TEXT_INPUT_H

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "ui/anim.h"
#include "ui/geom.h"
#include "ui/text_layout.h"
#include "ui/theme.h"
#include "ui/typography.h"
#include "ui/ui_renderer.h"

namespace nt::widgets {

struct TextEditSession {
    static constexpr size_t kNpos = static_cast<size_t>(-1);
    static constexpr size_t kMaxBytes = 20000;

    bool active = false;
    bool single_line = false;   // fields (names, titles): newlines become spaces
    std::string buffer;
    size_t caret = 0;           // byte offset, always on a codepoint boundary
    size_t anchor = kNpos;      // selection anchor, or kNpos when nothing is selected
    float caret_blink = 0.0f;

    // Set by main.cpp's key handler, consumed by DrawTextArea (which
    // knows the wrapped layout): -1 = Up, +1 = Down.
    int pending_vertical = 0;
    bool pending_vertical_shift = false;

    // Drawing/interaction state owned by DrawTextArea.
    float scroll_y = 0.0f;
    bool dragging = false;

    // ---- Selection ---------------------------------------------------
    bool HasSelection() const { return anchor != kNpos && anchor != caret; }
    size_t SelectionBegin() const { return std::min(anchor, caret); }
    size_t SelectionEnd() const { return std::max(anchor, caret); }

    std::string SelectedText() const {
        if (!HasSelection()) return "";
        return buffer.substr(SelectionBegin(), SelectionEnd() - SelectionBegin());
    }

    void SelectAll() {
        anchor = 0;
        caret = buffer.size();
        ResetBlink();
    }

    void DeleteSelection() {
        if (!HasSelection()) {
            anchor = kNpos;
            return;
        }
        size_t b = SelectionBegin(), e = SelectionEnd();
        buffer.erase(b, e - b);
        caret = b;
        anchor = kNpos;
    }

    // ---- Editing --------------------------------------------------------
    // Inserts text at the caret (replacing any selection). Normalizes
    // line endings to '\n', turns tabs into spaces and drops other
    // control characters, so pasted content can't corrupt the buffer.
    void InsertText(const std::string& utf8) {
        if (!active) return;
        std::string clean;
        clean.reserve(utf8.size());
        for (size_t i = 0; i < utf8.size(); ++i) {
            unsigned char c = static_cast<unsigned char>(utf8[i]);
            if (c == '\n' && single_line) {
                clean.push_back(' ');
            } else if (c == '\r') {
                clean.push_back(single_line ? ' ' : '\n');
                if (i + 1 < utf8.size() && utf8[i + 1] == '\n') ++i;
            } else if (c == '\t') {
                clean += "    ";
            } else if (c < 0x20 && c != '\n') {
                continue;
            } else if (c == 0x7F) {
                continue;
            } else {
                clean.push_back(static_cast<char>(c));
            }
        }
        DeleteSelection();
        if (buffer.size() + clean.size() > kMaxBytes) {
            size_t room = kMaxBytes > buffer.size() ? kMaxBytes - buffer.size() : 0;
            clean.resize(room);
            // Don't leave half of a multibyte character at the cut.
            while (!clean.empty() && text::IsContinuationByte(static_cast<unsigned char>(clean.back()))) clean.pop_back();
            if (!clean.empty() && static_cast<unsigned char>(clean.back()) >= 0xC0) clean.pop_back();
        }
        buffer.insert(caret, clean);
        caret += clean.size();
        ResetBlink();
    }

    // A single typed character (GLFW char callback).
    void FeedChar(unsigned int codepoint) {
        if (!active || codepoint < 0x20 || codepoint == 0x7F) return;
        std::string s;
        text::AppendUtf8(codepoint, s);
        InsertText(s);
    }

    void InsertNewline() { InsertText("\n"); }

    void Backspace(bool by_word) {
        if (!active) return;
        if (HasSelection()) {
            DeleteSelection();
        } else if (caret > 0) {
            size_t target = by_word ? WordStart(caret) : text::PrevBoundary(buffer, caret);
            buffer.erase(target, caret - target);
            caret = target;
        }
        anchor = kNpos;
        ResetBlink();
    }

    void Delete(bool by_word) {
        if (!active) return;
        if (HasSelection()) {
            DeleteSelection();
        } else if (caret < buffer.size()) {
            size_t target = by_word ? WordEnd(caret) : text::NextBoundary(buffer, caret);
            buffer.erase(caret, target - caret);
        }
        anchor = kNpos;
        ResetBlink();
    }

    // ---- Movement ---------------------------------------------------------
    void MoveLeft(bool shift, bool by_word) {
        if (!shift && HasSelection()) {
            caret = SelectionBegin();
            anchor = kNpos;
            ResetBlink();
            return;
        }
        MoveTo(by_word ? WordStart(caret) : text::PrevBoundary(buffer, caret), shift);
    }

    void MoveRight(bool shift, bool by_word) {
        if (!shift && HasSelection()) {
            caret = SelectionEnd();
            anchor = kNpos;
            ResetBlink();
            return;
        }
        MoveTo(by_word ? WordEnd(caret) : text::NextBoundary(buffer, caret), shift);
    }

    // Home/End move within the current paragraph (between '\n's), or
    // to the very start/end of the buffer with Ctrl.
    void MoveHome(bool shift, bool whole_buffer) {
        if (whole_buffer) {
            MoveTo(0, shift);
            return;
        }
        size_t nl = caret == 0 ? std::string::npos : buffer.rfind('\n', caret - 1);
        MoveTo(nl == std::string::npos ? 0 : nl + 1, shift);
    }

    void MoveEnd(bool shift, bool whole_buffer) {
        if (whole_buffer) {
            MoveTo(buffer.size(), shift);
            return;
        }
        size_t nl = buffer.find('\n', caret);
        MoveTo(nl == std::string::npos ? buffer.size() : nl, shift);
    }

    // Moves the caret to `pos` (byte offset); with `extend` the
    // selection grows from where it started.
    void MoveTo(size_t pos, bool extend) {
        pos = std::min(pos, buffer.size());
        if (extend) {
            if (anchor == kNpos) anchor = caret;
        } else {
            anchor = kNpos;
        }
        caret = pos;
        ResetBlink();
    }

    void Clear() {
        buffer.clear();
        caret = 0;
        anchor = kNpos;
        scroll_y = 0.0f;
        ResetBlink();
    }

    void SetText(const std::string& value) {
        Clear();
        buffer = value.substr(0, kMaxBytes);
        caret = buffer.size();
    }

    void ResetBlink() { caret_blink = 0.0f; }

private:
    static bool IsWordChar(unsigned char c) {
        return c >= 0x80 || std::isalnum(c) || c == '_' || c == '\'';
    }

    size_t WordStart(size_t pos) const {
        while (pos > 0 && !IsWordChar(static_cast<unsigned char>(buffer[pos - 1])) && buffer[pos - 1] != '\n') --pos;
        if (pos > 0 && buffer[pos - 1] == '\n') return pos - 1;
        while (pos > 0 && IsWordChar(static_cast<unsigned char>(buffer[pos - 1]))) --pos;
        return pos;
    }

    size_t WordEnd(size_t pos) const {
        while (pos < buffer.size() && !IsWordChar(static_cast<unsigned char>(buffer[pos])) && buffer[pos] != '\n') ++pos;
        if (pos < buffer.size() && buffer[pos] == '\n') return pos + 1;
        while (pos < buffer.size() && IsWordChar(static_cast<unsigned char>(buffer[pos]))) ++pos;
        return pos;
    }
};

// Geometry shared by MeasureTextAreaHeight and DrawTextArea.
namespace textarea {
constexpr float kPadX = 16.0f;
constexpr float kPadY = 12.0f;
constexpr float kSize = type::kBody;
inline float LineHeight() { return std::round(kSize * type::kLineHeight); }
}  // namespace textarea

// Height the text area wants for its current content (between
// min_lines and max_lines visible lines) at the given outer width -
// lets the caller lay out whatever sits above it before drawing.
inline float MeasureTextAreaHeight(const UiRenderer& ui, const TextEditSession& session, float width, int min_lines,
                                   int max_lines) {
    float inner_w = std::max(40.0f, width - textarea::kPadX * 2.0f);
    size_t lines = text::WrapPlain(ui, session.buffer, inner_w, textarea::kSize).size();
    int visible = std::clamp(static_cast<int>(lines), min_lines, max_lines);
    return textarea::kPadY * 2.0f + static_cast<float>(visible) * textarea::LineHeight();
}

// Draws the text area (no background - the caller draws the surface
// behind it) inside (x, y, w, h), and handles mouse selection,
// Up/Down caret movement and keeping the caret scrolled into view.
inline void DrawTextArea(UiRenderer& ui, const theme::Palette& pal, float x, float y, float w, float h,
                         TextEditSession& s, const std::string& placeholder, const UiInput& input, float dt) {
    using namespace textarea;
    const float lh = LineHeight();
    const float inner_x = x + kPadX;
    const float inner_y = y + kPadY;
    const float inner_w = std::max(40.0f, w - kPadX * 2.0f);
    const float inner_h = std::max(lh, h - kPadY * 2.0f);

    std::vector<text::LineSpan> lines = text::WrapPlain(ui, s.buffer, inner_w, kSize);

    auto caret_line = [&](size_t offset) { return text::LineIndexForOffset(lines, offset); };
    auto offset_at_point = [&](float mx, float my) {
        float rel_y = my - inner_y + s.scroll_y;
        int idx = static_cast<int>(std::floor(rel_y / lh));
        idx = std::clamp(idx, 0, static_cast<int>(lines.size()) - 1);
        return text::OffsetAtX(ui, s.buffer, lines[static_cast<size_t>(idx)], mx - inner_x, kSize);
    };

    // ---- Up / Down caret movement (needs the wrapped layout) -------------
    if (s.pending_vertical != 0) {
        size_t li = caret_line(s.caret);
        float cx = ui.MeasureText(s.buffer.substr(lines[li].start, s.caret - lines[li].start), kSize);
        size_t target;
        if (s.pending_vertical < 0) {
            target = li == 0 ? 0 : text::OffsetAtX(ui, s.buffer, lines[li - 1], cx, kSize);
        } else {
            target = li + 1 >= lines.size() ? s.buffer.size()
                                            : text::OffsetAtX(ui, s.buffer, lines[li + 1], cx, kSize);
        }
        s.MoveTo(target, s.pending_vertical_shift);
        s.pending_vertical = 0;
    }

    // ---- Mouse: click to place the caret, drag to select ---------------------
    const bool inside = PointInRect(input.mouse_x, input.mouse_y, x, y, w, h);
    if (input.pressed && inside) {
        s.dragging = true;
        s.MoveTo(offset_at_point(input.mouse_x, input.mouse_y), false);
        s.anchor = s.caret;
    } else if (s.dragging && input.mouse_down) {
        s.caret = offset_at_point(input.mouse_x, input.mouse_y);
        s.ResetBlink();
    }
    if (!input.mouse_down) {
        if (s.dragging && s.anchor == s.caret) s.anchor = TextEditSession::kNpos;
        s.dragging = false;
    }

    // ---- Keep the caret visible --------------------------------------------------
    size_t cl = caret_line(s.caret);
    float caret_top = static_cast<float>(cl) * lh;
    if (caret_top < s.scroll_y) s.scroll_y = caret_top;
    if (caret_top + lh > s.scroll_y + inner_h) s.scroll_y = caret_top + lh - inner_h;
    float max_scroll = std::max(0.0f, static_cast<float>(lines.size()) * lh - inner_h);
    s.scroll_y = std::clamp(s.scroll_y, 0.0f, max_scroll);

    ui.PushScissor(x + 2.0f, y + 2.0f, w - 4.0f, h - 4.0f);

    if (s.buffer.empty()) {
        ui.DrawText(inner_x, inner_y + (lh - kSize) * 0.5f, placeholder, pal.text_faint, kSize);
    }

    for (size_t i = 0; i < lines.size(); ++i) {
        float ly = inner_y + static_cast<float>(i) * lh - s.scroll_y;
        if (ly + lh < y || ly > y + h) continue;
        const text::LineSpan& ln = lines[i];

        if (s.HasSelection()) {
            size_t b = std::max(s.SelectionBegin(), ln.start);
            size_t e = std::min(s.SelectionEnd(), ln.end);
            // The selection runs past this line's end onto the next one
            // (across a hard newline): show a small stub for the newline.
            bool past_end = s.SelectionEnd() > ln.end && s.SelectionBegin() <= ln.end && i + 1 < lines.size();
            if (b < e || (past_end && b <= ln.end)) {
                size_t from = std::min(b, ln.end);
                size_t to = std::max(e, from);
                float sx0 = ui.MeasureText(s.buffer.substr(ln.start, from - ln.start), kSize);
                float sx1 = ui.MeasureText(s.buffer.substr(ln.start, to - ln.start), kSize);
                if (past_end) sx1 += 6.0f;
                ui.DrawRect(inner_x + sx0, ly, std::max(2.0f, sx1 - sx0), lh, pal.accent_soft);
            }
        }
        ui.DrawText(inner_x, ly + (lh - kSize) * 0.5f, s.buffer.substr(ln.start, ln.end - ln.start), pal.text_primary,
                    kSize);
    }

    if (s.active) {
        s.caret_blink += dt;
        bool on = std::fmod(s.caret_blink, 1.1f) < 0.65f;
        if (on) {
            const text::LineSpan& ln = lines[cl];
            float cx = ui.MeasureText(s.buffer.substr(ln.start, s.caret - ln.start), kSize);
            float cy = inner_y + static_cast<float>(cl) * lh - s.scroll_y;
            ui.DrawRect(inner_x + cx, cy + 3.0f, 1.5f, lh - 6.0f, pal.accent_text);
        }
    }

    ui.PopScissor();
}

}  // namespace nt::widgets

#endif  // NOTES_UI_TEXT_INPUT_H
