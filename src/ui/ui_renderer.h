// ui_renderer.h - minimal immediate-mode 2D renderer built directly on
// the GpuContext/wgpu plumbing: anti-aliased rounded rectangles,
// outlines, circles and soft shadows (all signed-distance-field
// shapes evaluated in the fragment shader), plus crisp text from a
// baked glyph atlas.
//
// Deliberately not a general-purpose UI toolkit: one pipeline, no
// layout system, no z-ordering beyond draw order.
//
// Coordinates: callers work in *logical* pixels (top-left origin).
// BeginFrame() is told the framebuffer size and the display scale
// factor (framebuffer px per logical px - 1.0 normally, 2.0 on a
// HiDPI screen); everything is multiplied by that scale internally,
// and fonts are baked at (size * scale) so text stays pixel-sharp.
//
// Text: UTF-8 in, glyphs from the atlas out. Three faces (see
// typography.h): Inter Regular, Inter SemiBold and JetBrains Mono,
// each baked at the fixed set of sizes the UI uses. Latin scripts
// only (ASCII, Latin-1, Latin Extended-A and common punctuation /
// arrows). If no TTF can be loaded at all, text falls back to the
// built-in 5x7 bitmap font (ASCII only) so the app still works.

#ifndef NOTES_UI_UI_RENDERER_H
#define NOTES_UI_UI_RENDERER_H

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "ui/typography.h"
#include "wgpu.h"

// Full include (not a forward declaration): stbtt_packedchar is an
// anonymous typedef'd struct and can't be forward-declared.
// STB_TRUETYPE_IMPLEMENTATION is defined exactly once, in
// ui_renderer.cpp.
#include "stb_truetype.h"

namespace nt {

struct UiColor {
    float r, g, b, a;
};

// Mouse state for the current frame, filled in by main.cpp.
//  - pressed : one-frame edge, true on the frame the left button went down
//  - clicked : one-frame edge, true on the frame it was released
//  - mouse_down : held state
struct UiInput {
    float mouse_x = -1.0f;
    float mouse_y = -1.0f;
    bool mouse_down = false;
    bool pressed = false;
    bool clicked = false;
    bool right_clicked = false;  // one-frame edge: right button released
    int click_count = 0;         // on the frame `pressed` is true: 1 single, 2 double, 3 triple click
    bool shift = false, ctrl = false, alt = false;
};

class UiRenderer {
public:
    UiRenderer() = default;
    ~UiRenderer();

    UiRenderer(const UiRenderer&) = delete;
    UiRenderer& operator=(const UiRenderer&) = delete;

    // Builds the shader/pipeline and bakes the font atlas for the
    // given display scale. Returns false (see last_error()) only for
    // GPU-level failures; a missing font file is not fatal (it prints
    // a warning and falls back - see the file comment).
    bool Create(WGPUDevice device, WGPUQueue queue, WGPUTextureFormat surface_format, float ui_scale,
                const FontPaths& fonts);

    // True if at least one TTF face loaded (false = bitmap fallback).
    bool UsingRealFont() const { return font_loaded_; }
    // True if the face actually loaded (as opposed to aliasing Regular).
    bool HasFace(Face face) const;
    // True if at least one CJK fallback font loaded.
    bool HasCjkFonts() const { return dyn_fonts_[0].loaded || dyn_fonts_[1].loaded; }

    // Han characters (kanji/hanzi) are shared between Japanese and
    // Chinese but drawn with different regional shapes. This picks which
    // font draws them: true = Japanese, false = Simplified Chinese.
    // Kana always uses the Japanese font. Call before drawing a frame.
    void SetCjkPreference(bool japanese) { cjk_japanese_ = japanese; }

    // Call at the start of every frame. fb_* = framebuffer size in
    // pixels, scale = framebuffer px per logical px.
    void BeginFrame(uint32_t fb_width, uint32_t fb_height, float scale);

    float scale() const { return scale_; }
    // Logical size of the current frame.
    float width() const { return screen_width_ / scale_; }
    float height() const { return screen_height_ / scale_; }

    // ---- Shapes (logical pixels) -------------------------------------
    // Sharp, pixel-aligned filled rectangle (no anti-aliasing needed).
    void DrawRect(float x, float y, float w, float h, UiColor color);
    // Anti-aliased rounded rectangle.
    void DrawRoundedRect(float x, float y, float w, float h, float radius, UiColor color);
    // Anti-aliased stroke drawn *inside* the rounded rect's bounds.
    void DrawRoundedRectOutline(float x, float y, float w, float h, float radius, float thickness,
                                UiColor color);
    void DrawCircle(float cx, float cy, float radius, UiColor color);
    // Soft drop shadow for a rounded rect: the shape is blurred by
    // `blur` px and offset by (dx, dy). Draw it *before* the shape.
    void DrawShadow(float x, float y, float w, float h, float radius, float blur, float dx, float dy,
                    UiColor color);

    // ---- Geometry (used by the 3D viewport and the plots) ------------------
    struct ImageVertex { float x, y, u, v; UiColor color; };
    void DrawTriangle(float x0, float y0, float x1, float y1, float x2, float y2, UiColor c);
    void DrawTriangleGradient(float x0, float y0, UiColor c0, float x1, float y1, UiColor c1, float x2, float y2, UiColor c2);
    // Anti-aliased line of the given width (logical px); round-ish ends are not needed for our uses.
    void DrawLine(float x0, float y0, float x1, float y1, float width, UiColor c);
    // Triangle list (3 vertices per triangle) textured with one image; vertex colour modulates the texel.
    void DrawImageTriangles(int image, const ImageVertex* v, int count);

    // ---- Text -----------------------------------------------------------
    // (x, y) is the top-left of the text's em box; `size` is the CSS-style
    // font size in logical px (use the constants in typography.h).
    // `italic` slants the glyphs (no italic font files are needed: the quads are sheared).
    void DrawText(float x, float y, const std::string& text, UiColor color, float size,
                  Face face = Face::Regular, bool italic = false);
    float MeasureText(const std::string& text, float size, Face face = Face::Regular) const;
    // Advance of one codepoint in logical px. The editor lays text out per character with this,
    // which gives exactly the same widths DrawText produces.
    float GlyphAdvance(uint32_t codepoint, float size, Face face = Face::Regular) const;

    // ---- Images ---------------------------------------------------------------
    // RGBA8 pixels (straight alpha) are uploaded to their own GPU texture. Returns -1 on failure.
    using ImageId = int;
    ImageId CreateImage(const uint8_t* rgba, int width, int height);
    void DestroyImage(ImageId id);
    // Draws the image stretched into (x, y, w, h) (logical px), multiplied by `tint`.
    void DrawImage(ImageId id, float x, float y, float w, float h, UiColor tint = UiColor{1, 1, 1, 1});

    // ---- Clipping ---------------------------------------------------------
    // Everything drawn between PushScissor and PopScissor is clipped to
    // the intersection with any enclosing scissor. Always pair calls.
    void PushScissor(float x, float y, float w, float h);
    void PopScissor();

    // Uploads the frame's vertices and issues the draw calls into the
    // given render pass.
    void EndFrame(WGPURenderPassEncoder pass);

    const std::string& last_error() const { return last_error_; }

private:
    // One vertex serves both text and SDF shapes (see the shader in the
    // .cpp). Shape fields are in *physical* pixels.
    struct Vertex {
        float x, y;            // NDC position
        float r, g, b, a;      // color
        float u, v;            // atlas UV (text / solid rects)
        float lx, ly;          // position relative to the shape's center
        float hw, hh;          // half extents of the shape
        float radius, param;   // corner radius; outline thickness / shadow blur
        float kind;            // 0 atlas, 1 fill, 2 outline, 3 shadow, 4 image
    };

    struct ScissorRectPx {
        uint32_t x = 0, y = 0, w = 0, h = 0;
    };

    struct Batch {
        ScissorRectPx rect;
        size_t vertex_start = 0;
        size_t vertex_count = 0;
        int image = -1;  // -1: the font atlas; otherwise an index into images_
    };

    struct ImageData {
        WGPUTexture texture = nullptr;
        WGPUTextureView view = nullptr;
        WGPUBindGroup bind_group = nullptr;
        bool alive = false;
    };

    // The glyphs of one face baked at one size.
    struct SizeSet {
        float logical_size = 0.0f;
        std::unordered_map<uint32_t, stbtt_packedchar> glyphs;
    };
    struct FaceData {
        bool loaded = false;
        std::vector<SizeSet> sizes;
    };

    struct GlyphRef {
        const stbtt_packedchar* glyph = nullptr;
        float ratio = 1.0f;  // requested size / baked size (1.0 when exact)
    };

    // A fallback font whose glyphs are rasterized lazily (CJK).
    struct DynFont {
        std::vector<unsigned char> data;
        stbtt_fontinfo info{};
        bool loaded = false;
    };
    // One lazily rasterized glyph living in the dynamic part of the atlas.
    struct DynGlyph {
        float u0 = 0, v0 = 0, u1 = 0, v1 = 0;
        float xoff = 0, yoff = 0, w = 0, h = 0;  // physical px, relative to pen/baseline
        float advance = 0;                       // physical px
        bool empty = true;
    };

    bool BakeAllFonts(const FontPaths& fonts, std::vector<uint8_t>& atlas_pixels);
    bool BakeFace(stbtt_pack_context& pack_ctx, Face face, const std::string& path,
                  const std::vector<float>& logical_sizes);

    const FaceData& FaceFor(Face face) const;
    const SizeSet* FindSizeSet(const FaceData& data, float size) const;
    GlyphRef FindGlyph(const SizeSet* primary, const SizeSet* fallback, uint32_t cp, float size) const;
    GlyphRef ReplacementGlyph(const SizeSet* primary, float size) const;

    bool LoadDynFont(int index, const std::string& path);
    int PickDynFont(uint32_t cp) const;
    const DynGlyph* GetDynGlyph(uint32_t cp, float size);
    float DynAdvance(uint32_t cp, float size) const;  // physical px
    void ResetDynamicAtlas();

    void DrawTextTTF(float x, float y, const std::string& text, UiColor color, float size, Face face, bool italic);
    void DrawTextBitmap(float x, float y, const std::string& text, UiColor color, float size);
    float MeasureTextTTF(const std::string& text, float size, Face face) const;
    float MeasureTextBitmap(const std::string& text, float size) const;

    // Vertex emission. Positions are physical pixels.
    // `shear` slants the quad around `baseline` (italic): x moves by shear * (baseline - y).
    void PushAtlasQuad(float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1,
                       UiColor color, float shear = 0.0f, float baseline = 0.0f);
    void PushShapeQuad(float cx, float cy, float hw, float hh, float radius, float param, float kind,
                       float expand, UiColor color);
    void PushVertex(float px, float py, UiColor color, float u, float v, float lx, float ly, float hw,
                    float hh, float radius, float param, float kind);

    void EnsureVertexCapacity(size_t vertex_count);
    void FlushBatch();
    ScissorRectPx CurrentScissorRect() const;

    WGPUDevice device_ = nullptr;
    WGPUQueue queue_ = nullptr;
    WGPUTextureFormat surface_format_ = WGPUTextureFormat_BGRA8Unorm;

    WGPUShaderModule shader_module_ = nullptr;
    WGPUBindGroupLayout bind_group_layout_ = nullptr;
    WGPUPipelineLayout pipeline_layout_ = nullptr;
    WGPURenderPipeline pipeline_ = nullptr;

    WGPUTexture font_texture_ = nullptr;
    WGPUTextureView font_texture_view_ = nullptr;
    WGPUSampler font_sampler_ = nullptr;
    WGPUBindGroup font_bind_group_ = nullptr;

    WGPUBuffer vertex_buffer_ = nullptr;
    size_t vertex_buffer_capacity_ = 0;  // in vertices

    std::vector<ImageData> images_;
    int current_image_ = -1;

    std::vector<Vertex> vertices_;
    std::vector<ScissorRectPx> scissor_stack_;
    std::vector<Batch> batches_;
    size_t current_batch_start_ = 0;

    float screen_width_ = 1.0f;   // framebuffer px
    float screen_height_ = 1.0f;
    float scale_ = 1.0f;          // framebuffer px per logical px

    // --- Font atlas state ------------------------------------------------
    bool font_loaded_ = false;
    int atlas_size_ = 2048;
    float atlas_scale_ = 1.0f;  // the scale the atlas was baked for
    float white_u_ = 0.0f, white_v_ = 0.0f;
    FaceData faces_[3];

    // Lazy CJK glyphs: index 0 = Japanese, 1 = Simplified Chinese.
    DynFont dyn_fonts_[2];
    bool cjk_japanese_ = true;
    std::unordered_map<uint64_t, DynGlyph> dyn_glyphs_;
    mutable std::unordered_map<uint64_t, float> dyn_advance_em_;
    int static_bottom_ = 0;  // first atlas row not used by the baked glyphs
    int dyn_x_ = 0, dyn_y_ = 0, dyn_row_h_ = 0;

    std::string last_error_;
};

}  // namespace nt

#endif  // NOTES_UI_UI_RENDERER_H
