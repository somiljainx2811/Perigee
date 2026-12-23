// ui_renderer.cpp - see ui_renderer.h for scope notes.

#include "ui/ui_renderer.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#if defined(__linux__)
#include <filesystem>
#include <system_error>
#endif

#include "ui/anim.h"
#include "ui/font5x7.h"

#define STB_TRUETYPE_IMPLEMENTATION
#include "stb_truetype.h"

namespace nt {

namespace {

WGPUStringView ToStringView(const char* text) {
    return WGPUStringView{text, WGPU_STRLEN};
}

// Bottom rows of the atlas reserved and forced to solid white *before*
// baking; the packer is told the bakeable region excludes them.
// DrawRect samples a texel from this band so "solid" and "glyph"
// vertices can share one pipeline and one bind group.
constexpr int kWhiteMarginRows = 4;

// Fraction of the font size from the top of the text's em box down to
// the baseline. Inter and JetBrains Mono both have cap height ~0.73em,
// so this puts caps/digits visually centered in an em-high box.
constexpr float kBaselineRatio = 0.80f;

// One pipeline draws everything. Vertices carry both an atlas UV (text
// and solid rects) and a signed-distance-field description of a
// rounded rect (fills, outlines, circles, soft shadows); `kind`
// selects which one the fragment shader evaluates. The atlas is
// sampled unconditionally (before any branching) because
// textureSample must be called from uniform control flow.
constexpr const char* kShaderSource = R"(
struct VertexInput {
    @location(0) position: vec2<f32>,
    @location(1) color: vec4<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) local: vec2<f32>,
    @location(4) shape: vec4<f32>,
    @location(5) kind: f32,
};

struct VertexOutput {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) local: vec2<f32>,
    @location(3) @interpolate(flat) shape: vec4<f32>,
    @location(4) @interpolate(flat) kind: f32,
};

@group(0) @binding(0) var font_texture: texture_2d<f32>;
@group(0) @binding(1) var font_sampler: sampler;

@vertex
fn vs_main(in: VertexInput) -> VertexOutput {
    var out: VertexOutput;
    out.clip_position = vec4<f32>(in.position, 0.0, 1.0);
    out.color = in.color;
    out.uv = in.uv;
    out.local = in.local;
    out.shape = in.shape;
    out.kind = in.kind;
    return out;
}

fn sd_round_box(p: vec2<f32>, half_size: vec2<f32>, radius: f32) -> f32 {
    let q = abs(p) - half_size + vec2<f32>(radius, radius);
    return length(max(q, vec2<f32>(0.0, 0.0))) + min(max(q.x, q.y), 0.0) - radius;
}

@fragment
fn fs_main(in: VertexOutput) -> @location(0) vec4<f32> {
    let tex = textureSample(font_texture, font_sampler, in.uv);
    if (in.kind < 0.5) {
        return vec4<f32>(in.color.rgb, in.color.a * tex.r);
    }
    if (in.kind > 3.5) {
        // An image: RGBA texture times the tint colour.
        return tex * in.color;
    }

    let d = sd_round_box(in.local, in.shape.xy, in.shape.z);
    var coverage = 0.0;
    if (in.kind < 1.5) {
        // Filled rounded rect with ~1px anti-aliased edge.
        coverage = clamp(0.5 - d, 0.0, 1.0);
    } else if (in.kind < 2.5) {
        // Stroke of width shape.w, drawn inside the shape's bounds.
        let outer = clamp(0.5 - d, 0.0, 1.0);
        let inner = clamp(d + in.shape.w + 0.5, 0.0, 1.0);
        coverage = outer * inner;
    } else {
        // Soft shadow: fades out over shape.w pixels either side of the edge.
        let blur = max(in.shape.w, 0.5);
        coverage = 1.0 - smoothstep(-blur, blur, d);
    }
    return vec4<f32>(in.color.rgb, in.color.a * coverage);
}
)";

// Decodes one UTF-8 codepoint starting at text[pos] and advances pos
// past it. Malformed/truncated sequences decode as U+FFFD and advance
// one byte, so corrupt input (e.g. an LLM reply cut mid-character)
// can never loop forever.
uint32_t DecodeUtf8(const std::string& text, size_t& pos) {
    unsigned char c = static_cast<unsigned char>(text[pos]);
    if (c < 0x80) {
        pos += 1;
        return c;
    }
    int extra;
    uint32_t cp;
    if ((c & 0xE0) == 0xC0) {
        extra = 1;
        cp = c & 0x1F;
    } else if ((c & 0xF0) == 0xE0) {
        extra = 2;
        cp = c & 0x0F;
    } else if ((c & 0xF8) == 0xF0) {
        extra = 3;
        cp = c & 0x07;
    } else {
        pos += 1;
        return 0xFFFD;
    }
    if (pos + static_cast<size_t>(extra) >= text.size()) {
        pos += 1;
        return 0xFFFD;
    }
    for (int i = 1; i <= extra; ++i) {
        unsigned char cc = static_cast<unsigned char>(text[pos + static_cast<size_t>(i)]);
        if ((cc & 0xC0) != 0x80) {
            pos += 1;
            return 0xFFFD;
        }
        cp = (cp << 6) | (cc & 0x3F);
    }
    pos += static_cast<size_t>(extra) + 1;
    return cp;
}

// Codepoints baked up front for every face: ASCII, Latin-1 Supplement,
// Latin Extended-A, a few Latin Extended-B letters (pinyin tone vowels,
// Romanian), Cyrillic (Russian/Ukrainian), general punctuation (dashes,
// curly quotes, bullet, ellipsis), euro/trademark, arrows and the minus
// sign. Anything a particular font doesn't contain is filtered out at
// bake time; everything else (CJK, rarer scripts) is rasterized lazily.
std::vector<int> FullCodepoints() {
    std::vector<int> cps;
    auto add_range = [&](int first, int last) {
        for (int cp = first; cp <= last; ++cp) cps.push_back(cp);
    };
    add_range(0x20, 0x7E);
    add_range(0xA0, 0xFF);
    add_range(0x100, 0x17F);
    add_range(0x1CD, 0x1DC);  // ǎ ǐ ǒ ǔ ǖ ǘ ǚ ǜ (pinyin)
    add_range(0x218, 0x21B);  // ș ț (Romanian)
    add_range(0x400, 0x45F);  // Cyrillic
    add_range(0x490, 0x491);  // Ukrainian ґ
    add_range(0x2010, 0x2015);
    add_range(0x2018, 0x201F);
    add_range(0x2020, 0x2022);
    cps.push_back(0x2026);
    cps.push_back(0x20AC);
    cps.push_back(0x2122);
    add_range(0x2190, 0x2193);
    cps.push_back(0x2212);
    cps.push_back(0x2713);
    cps.push_back(0x2717);
    for (int cp : {0x25A0, 0x25B2, 0x25B6, 0x25BC, 0x25CF, 0x2605}) cps.push_back(cp);  // ■ ▲ ▶ ▼ ● ★ (icons)
    cps.push_back(0xFFFD);
    return cps;
}

// Large display sizes (stat numbers, titles) only ever show UI text, so
// they get a much smaller set - this keeps the atlas small on HiDPI.
std::vector<int> BasicCodepoints() {
    std::vector<int> cps;
    for (int cp = 0x20; cp <= 0x7E; ++cp) cps.push_back(cp);
    for (int cp = 0xA0; cp <= 0xFF; ++cp) cps.push_back(cp);
    cps.push_back(0x2026);
    cps.push_back(0xFFFD);
    return cps;
}

bool IsZeroWidth(uint32_t cp) {
    return (cp >= 0x200B && cp <= 0x200F) || (cp >= 0xFE00 && cp <= 0xFE0F) || cp == 0x2060 || cp == 0xFEFF;
}

#if defined(__linux__)
// If a bundled font is missing next to the executable, look for a
// usable system font by file name anywhere under the standard font
// directories (independent of a distro's sub-folder naming).
std::string FindSystemFont(const std::vector<std::string>& candidates) {
    namespace fs = std::filesystem;
    std::vector<fs::path> roots = {"/usr/share/fonts", "/usr/local/share/fonts"};
    if (const char* home = std::getenv("HOME")) {
        roots.push_back(fs::path(home) / ".local/share/fonts");
        roots.push_back(fs::path(home) / ".fonts");
    }
    if (const char* xdg = std::getenv("XDG_DATA_HOME")) roots.push_back(fs::path(xdg) / "fonts");

    std::vector<std::pair<std::string, std::string>> found;  // filename, full path
    for (const fs::path& root : roots) {
        std::error_code ec;
        if (!fs::is_directory(root, ec)) continue;
        fs::recursive_directory_iterator it(root, fs::directory_options::skip_permission_denied, ec), end;
        for (; !ec && it != end; it.increment(ec)) {
            std::error_code fec;
            if (!it->is_regular_file(fec)) continue;
            found.emplace_back(it->path().filename().string(), it->path().string());
        }
    }
    for (const std::string& name : candidates) {
        for (const auto& f : found) {
            if (f.first == name) return f.second;
        }
    }
    return {};
}
#endif

std::string ResolveFont(const std::string& wanted, const std::vector<std::string>& system_candidates) {
    if (!wanted.empty()) {
        std::ifstream probe(wanted, std::ios::binary);
        if (probe) return wanted;
        // Also accept the same font as .otf (the static Noto CJK files are OpenType).
        if (wanted.size() > 4 && wanted.compare(wanted.size() - 4, 4, ".ttf") == 0) {
            std::string alt = wanted.substr(0, wanted.size() - 4) + ".otf";
            std::ifstream probe_otf(alt, std::ios::binary);
            if (probe_otf) return alt;
        }
    }
#if defined(__linux__)
    std::string system_font = FindSystemFont(system_candidates);
    if (!system_font.empty()) {
        std::fprintf(stderr, "[UiRenderer] \"%s\" not found - using system font %s\n", wanted.c_str(),
                     system_font.c_str());
        return system_font;
    }
#elif defined(_WIN32)
    for (const std::string& name : system_candidates) {
        std::string path = "C:\\Windows\\Fonts\\" + name;
        std::ifstream probe(path, std::ios::binary);
        if (probe) {
            std::fprintf(stderr, "[UiRenderer] \"%s\" not found - using system font %s\n", wanted.c_str(),
                         path.c_str());
            return path;
        }
    }
#else
    (void)system_candidates;
#endif
    return wanted;
}

}  // namespace

UiRenderer::~UiRenderer() {
    for (ImageData& img : images_) {
        if (img.bind_group) wgpuBindGroupRelease(img.bind_group);
        if (img.view) wgpuTextureViewRelease(img.view);
        if (img.texture) wgpuTextureRelease(img.texture);
    }
    if (font_bind_group_) wgpuBindGroupRelease(font_bind_group_);
    if (font_sampler_) wgpuSamplerRelease(font_sampler_);
    if (font_texture_view_) wgpuTextureViewRelease(font_texture_view_);
    if (font_texture_) wgpuTextureRelease(font_texture_);
    if (vertex_buffer_) wgpuBufferRelease(vertex_buffer_);
    if (pipeline_) wgpuRenderPipelineRelease(pipeline_);
    if (pipeline_layout_) wgpuPipelineLayoutRelease(pipeline_layout_);
    if (bind_group_layout_) wgpuBindGroupLayoutRelease(bind_group_layout_);
    if (shader_module_) wgpuShaderModuleRelease(shader_module_);
}

bool UiRenderer::Create(WGPUDevice device, WGPUQueue queue, WGPUTextureFormat surface_format, float ui_scale,
                        const FontPaths& fonts) {
    device_ = device;
    queue_ = queue;
    surface_format_ = surface_format;
    scale_ = std::clamp(ui_scale, 1.0f, 3.0f);
    // Glyphs are baked for at most 2x; on a 3x display text is scaled up
    // slightly rather than exhausting the atlas.
    atlas_scale_ = std::min(scale_, 2.0f);
    atlas_size_ = 4096;  // upper part: baked glyphs; the rest: lazy CJK glyphs

    WGPUShaderSourceWGSL wgsl_source{};
    wgsl_source.chain.next = nullptr;
    wgsl_source.chain.sType = WGPUSType_ShaderSourceWGSL;
    wgsl_source.code = ToStringView(kShaderSource);

    WGPUShaderModuleDescriptor shader_descriptor{};
    shader_descriptor.nextInChain = reinterpret_cast<WGPUChainedStruct*>(&wgsl_source);
    shader_descriptor.label = ToStringView("NotesUiShader");

    shader_module_ = wgpuDeviceCreateShaderModule(device_, &shader_descriptor);
    if (!shader_module_) {
        last_error_ = "wgpuDeviceCreateShaderModule failed for the UI shader";
        return false;
    }

    // Bind group layout: atlas texture (binding 0) + sampler (binding 1).
    // Only the substruct each entry actually uses is touched; wgpu-native
    // decides an entry's kind by comparing every substruct's discriminant
    // to its *_BindingNotUsed value (0), so leaving the others zeroed is
    // required - writing "_Undefined" into them makes it read the entry
    // as buffer+sampler+texture at once.
    WGPUBindGroupLayoutEntry bgl_entries[2]{};

    bgl_entries[0].binding = 0;
    bgl_entries[0].visibility = WGPUShaderStage_Fragment;
    bgl_entries[0].texture.sampleType = WGPUTextureSampleType_Float;
    bgl_entries[0].texture.viewDimension = WGPUTextureViewDimension_2D;
    bgl_entries[0].texture.multisampled = false;

    bgl_entries[1].binding = 1;
    bgl_entries[1].visibility = WGPUShaderStage_Fragment;
    bgl_entries[1].sampler.type = WGPUSamplerBindingType_Filtering;

    WGPUBindGroupLayoutDescriptor bgl_descriptor{};
    bgl_descriptor.label = ToStringView("NotesFontBindGroupLayout");
    bgl_descriptor.entryCount = 2;
    bgl_descriptor.entries = bgl_entries;

    bind_group_layout_ = wgpuDeviceCreateBindGroupLayout(device_, &bgl_descriptor);
    if (!bind_group_layout_) {
        last_error_ = "wgpuDeviceCreateBindGroupLayout failed for the font atlas";
        return false;
    }

    WGPUPipelineLayoutDescriptor layout_descriptor{};
    layout_descriptor.nextInChain = nullptr;
    layout_descriptor.label = ToStringView("NotesUiPipelineLayout");
    layout_descriptor.bindGroupLayoutCount = 1;
    layout_descriptor.bindGroupLayouts = &bind_group_layout_;

    pipeline_layout_ = wgpuDeviceCreatePipelineLayout(device_, &layout_descriptor);
    if (!pipeline_layout_) {
        last_error_ = "wgpuDeviceCreatePipelineLayout failed for the UI pipeline";
        return false;
    }

    WGPUVertexAttribute attributes[6];
    attributes[0].format = WGPUVertexFormat_Float32x2;  // position
    attributes[0].offset = offsetof(Vertex, x);
    attributes[0].shaderLocation = 0;
    attributes[1].format = WGPUVertexFormat_Float32x4;  // color
    attributes[1].offset = offsetof(Vertex, r);
    attributes[1].shaderLocation = 1;
    attributes[2].format = WGPUVertexFormat_Float32x2;  // uv
    attributes[2].offset = offsetof(Vertex, u);
    attributes[2].shaderLocation = 2;
    attributes[3].format = WGPUVertexFormat_Float32x2;  // local
    attributes[3].offset = offsetof(Vertex, lx);
    attributes[3].shaderLocation = 3;
    attributes[4].format = WGPUVertexFormat_Float32x4;  // hw, hh, radius, param
    attributes[4].offset = offsetof(Vertex, hw);
    attributes[4].shaderLocation = 4;
    attributes[5].format = WGPUVertexFormat_Float32;  // kind
    attributes[5].offset = offsetof(Vertex, kind);
    attributes[5].shaderLocation = 5;

    WGPUVertexBufferLayout vertex_buffer_layout{};
    vertex_buffer_layout.stepMode = WGPUVertexStepMode_Vertex;
    vertex_buffer_layout.arrayStride = sizeof(Vertex);
    vertex_buffer_layout.attributeCount = 6;
    vertex_buffer_layout.attributes = attributes;

    WGPUBlendComponent color_blend{};
    color_blend.operation = WGPUBlendOperation_Add;
    color_blend.srcFactor = WGPUBlendFactor_SrcAlpha;
    color_blend.dstFactor = WGPUBlendFactor_OneMinusSrcAlpha;

    WGPUBlendComponent alpha_blend{};
    alpha_blend.operation = WGPUBlendOperation_Add;
    alpha_blend.srcFactor = WGPUBlendFactor_One;
    alpha_blend.dstFactor = WGPUBlendFactor_OneMinusSrcAlpha;

    WGPUBlendState blend_state{};
    blend_state.color = color_blend;
    blend_state.alpha = alpha_blend;

    WGPUColorTargetState color_target{};
    color_target.nextInChain = nullptr;
    color_target.format = surface_format_;
    color_target.blend = &blend_state;
    color_target.writeMask = WGPUColorWriteMask_All;

    WGPUFragmentState fragment_state{};
    fragment_state.nextInChain = nullptr;
    fragment_state.module = shader_module_;
    fragment_state.entryPoint = ToStringView("fs_main");
    fragment_state.constantCount = 0;
    fragment_state.constants = nullptr;
    fragment_state.targetCount = 1;
    fragment_state.targets = &color_target;

    WGPURenderPipelineDescriptor pipeline_descriptor{};
    pipeline_descriptor.nextInChain = nullptr;
    pipeline_descriptor.label = ToStringView("NotesUiPipeline");
    pipeline_descriptor.layout = pipeline_layout_;
    pipeline_descriptor.vertex.nextInChain = nullptr;
    pipeline_descriptor.vertex.module = shader_module_;
    pipeline_descriptor.vertex.entryPoint = ToStringView("vs_main");
    pipeline_descriptor.vertex.constantCount = 0;
    pipeline_descriptor.vertex.constants = nullptr;
    pipeline_descriptor.vertex.bufferCount = 1;
    pipeline_descriptor.vertex.buffers = &vertex_buffer_layout;
    pipeline_descriptor.primitive.nextInChain = nullptr;
    pipeline_descriptor.primitive.topology = WGPUPrimitiveTopology_TriangleList;
    pipeline_descriptor.primitive.stripIndexFormat = WGPUIndexFormat_Undefined;
    pipeline_descriptor.primitive.frontFace = WGPUFrontFace_CCW;
    pipeline_descriptor.primitive.cullMode = WGPUCullMode_None;
    pipeline_descriptor.primitive.unclippedDepth = false;
    pipeline_descriptor.depthStencil = nullptr;
    pipeline_descriptor.multisample.nextInChain = nullptr;
    pipeline_descriptor.multisample.count = 1;
    pipeline_descriptor.multisample.mask = ~0u;
    pipeline_descriptor.multisample.alphaToCoverageEnabled = false;
    pipeline_descriptor.fragment = &fragment_state;

    pipeline_ = wgpuDeviceCreateRenderPipeline(device_, &pipeline_descriptor);
    if (!pipeline_) {
        last_error_ = "wgpuDeviceCreateRenderPipeline failed for the UI pipeline";
        return false;
    }

    // --- Font atlas: always create a valid GPU texture, whether or not
    // any font loads. A failed bake leaves only the white margin
    // behind: shapes still render, text falls back to the 5x7 font.
    std::vector<uint8_t> atlas_pixels(static_cast<size_t>(atlas_size_) * static_cast<size_t>(atlas_size_), 0);
    for (int row = atlas_size_ - kWhiteMarginRows; row < atlas_size_; ++row) {
        std::fill_n(atlas_pixels.data() + static_cast<size_t>(row) * static_cast<size_t>(atlas_size_),
                    atlas_size_, static_cast<uint8_t>(255));
    }
    white_u_ = 2.0f / static_cast<float>(atlas_size_);
    white_v_ = (static_cast<float>(atlas_size_) - 2.0f) / static_cast<float>(atlas_size_);

    font_loaded_ = BakeAllFonts(fonts, atlas_pixels);

    // Lazy CJK fallbacks. TTC collections (the Fedora noto-cjk package)
    // are handled: index 0 = Japanese, 2 = Simplified Chinese.
    LoadDynFont(0, ResolveFont(fonts.cjk_jp, {"NotoSansJP-Regular.ttf", "NotoSansJP-Regular.otf",
                                              "NotoSansCJKjp-Regular.otf", "NotoSansCJK-Regular.ttc",
                                              "msgothic.ttc", "YuGothR.ttc"}));
    LoadDynFont(1, ResolveFont(fonts.cjk_sc, {"NotoSansSC-Regular.ttf", "NotoSansSC-Regular.otf",
                                              "NotoSansCJKsc-Regular.otf", "NotoSansCJK-Regular.ttc",
                                              "msyh.ttc", "simsun.ttc"}));
    dyn_x_ = 0;
    dyn_y_ = static_bottom_ + 2;
    dyn_row_h_ = 0;
    if (!HasCjkFonts()) {
        std::fprintf(stderr,
                     "[UiRenderer] no CJK font found (NotoSansJP-Regular.ttf / NotoSansSC-Regular.ttf) - "
                     "Japanese and Chinese characters will show as '?'.\n");
    }
    if (!font_loaded_) {
        std::fprintf(stderr,
                     "[UiRenderer] couldn't load any UI font (looked for \"%s\") - falling back to the "
                     "built-in 5x7 bitmap font. Text will render, just blockier.\n",
                     fonts.regular.c_str());
    }

    WGPUTextureDescriptor texture_descriptor{};
    texture_descriptor.label = ToStringView("NotesFontAtlas");
    texture_descriptor.usage = WGPUTextureUsage_TextureBinding | WGPUTextureUsage_CopyDst;
    texture_descriptor.dimension = WGPUTextureDimension_2D;
    texture_descriptor.size =
        WGPUExtent3D{static_cast<uint32_t>(atlas_size_), static_cast<uint32_t>(atlas_size_), 1};
    texture_descriptor.format = WGPUTextureFormat_R8Unorm;
    texture_descriptor.mipLevelCount = 1;
    texture_descriptor.sampleCount = 1;
    texture_descriptor.viewFormatCount = 0;
    texture_descriptor.viewFormats = nullptr;

    font_texture_ = wgpuDeviceCreateTexture(device_, &texture_descriptor);
    if (!font_texture_) {
        last_error_ = "wgpuDeviceCreateTexture failed for the font atlas";
        return false;
    }

    WGPUTexelCopyTextureInfo copy_dst{};
    copy_dst.texture = font_texture_;
    copy_dst.mipLevel = 0;
    copy_dst.origin = WGPUOrigin3D{0, 0, 0};
    copy_dst.aspect = WGPUTextureAspect_All;

    WGPUTexelCopyBufferLayout copy_layout{};
    copy_layout.offset = 0;
    copy_layout.bytesPerRow = static_cast<uint32_t>(atlas_size_);
    copy_layout.rowsPerImage = static_cast<uint32_t>(atlas_size_);

    WGPUExtent3D copy_size{static_cast<uint32_t>(atlas_size_), static_cast<uint32_t>(atlas_size_), 1};
    wgpuQueueWriteTexture(queue_, &copy_dst, atlas_pixels.data(), atlas_pixels.size(), &copy_layout, &copy_size);

    WGPUTextureViewDescriptor view_descriptor{};
    view_descriptor.label = ToStringView("NotesFontAtlasView");
    view_descriptor.format = WGPUTextureFormat_R8Unorm;
    view_descriptor.dimension = WGPUTextureViewDimension_2D;
    view_descriptor.baseMipLevel = 0;
    view_descriptor.mipLevelCount = 1;
    view_descriptor.baseArrayLayer = 0;
    view_descriptor.arrayLayerCount = 1;
    view_descriptor.aspect = WGPUTextureAspect_All;

    font_texture_view_ = wgpuTextureCreateView(font_texture_, &view_descriptor);
    if (!font_texture_view_) {
        last_error_ = "wgpuTextureCreateView failed for the font atlas";
        return false;
    }

    WGPUSamplerDescriptor sampler_descriptor{};
    sampler_descriptor.label = ToStringView("NotesFontSampler");
    sampler_descriptor.addressModeU = WGPUAddressMode_ClampToEdge;
    sampler_descriptor.addressModeV = WGPUAddressMode_ClampToEdge;
    sampler_descriptor.addressModeW = WGPUAddressMode_ClampToEdge;
    sampler_descriptor.magFilter = WGPUFilterMode_Linear;
    sampler_descriptor.minFilter = WGPUFilterMode_Linear;
    sampler_descriptor.mipmapFilter = WGPUMipmapFilterMode_Nearest;
    sampler_descriptor.lodMinClamp = 0.0f;
    sampler_descriptor.lodMaxClamp = 1.0f;
    sampler_descriptor.maxAnisotropy = 1;

    font_sampler_ = wgpuDeviceCreateSampler(device_, &sampler_descriptor);
    if (!font_sampler_) {
        last_error_ = "wgpuDeviceCreateSampler failed for the font atlas";
        return false;
    }

    WGPUBindGroupEntry bg_entries[2]{};
    bg_entries[0].binding = 0;
    bg_entries[0].textureView = font_texture_view_;
    bg_entries[1].binding = 1;
    bg_entries[1].sampler = font_sampler_;

    WGPUBindGroupDescriptor bg_descriptor{};
    bg_descriptor.label = ToStringView("NotesFontBindGroup");
    bg_descriptor.layout = bind_group_layout_;
    bg_descriptor.entryCount = 2;
    bg_descriptor.entries = bg_entries;

    font_bind_group_ = wgpuDeviceCreateBindGroup(device_, &bg_descriptor);
    if (!font_bind_group_) {
        last_error_ = "wgpuDeviceCreateBindGroup failed for the font atlas";
        return false;
    }

    EnsureVertexCapacity(8192);
    return true;
}

// ---------------------------------------------------------------------
// Font baking
// ---------------------------------------------------------------------

bool UiRenderer::BakeAllFonts(const FontPaths& fonts, std::vector<uint8_t>& atlas_pixels) {
    stbtt_pack_context pack_ctx;
    if (!stbtt_PackBegin(&pack_ctx, atlas_pixels.data(), atlas_size_, atlas_size_ - kWhiteMarginRows, atlas_size_,
                         1, nullptr)) {
        return false;
    }
    // Glyphs are baked at the exact on-screen size, so no
    // oversampling is needed.
    stbtt_PackSetOversampling(&pack_ctx, 1, 1);

    const std::vector<float> text_sizes = type::TextSizes();
    const std::vector<float> mono_sizes = type::MonoSizes();

    // System fallbacks, used only if the bundled file is missing.
    const std::string regular = ResolveFont(fonts.regular,
        {"Inter-Regular.ttf", "Inter-Regular.otf", "NotoSans-Regular.ttf", "DejaVuSans.ttf",
         "LiberationSans-Regular.ttf", "segoeui.ttf", "arial.ttf"});
    const std::string bold = ResolveFont(fonts.bold,
        {"Inter-SemiBold.ttf", "Inter-Bold.ttf", "Inter-SemiBold.otf", "NotoSans-SemiBold.ttf",
         "NotoSans-Bold.ttf", "DejaVuSans-Bold.ttf", "LiberationSans-Bold.ttf", "segoeuib.ttf", "arialbd.ttf"});
    const std::string mono = ResolveFont(fonts.mono,
        {"JetBrainsMono-Regular.ttf", "DejaVuSansMono.ttf", "NotoSansMono-Regular.ttf",
         "LiberationMono-Regular.ttf", "consola.ttf"});

    bool any = false;
    any |= BakeFace(pack_ctx, Face::Regular, regular, text_sizes);
    any |= BakeFace(pack_ctx, Face::Bold, bold, text_sizes);
    any |= BakeFace(pack_ctx, Face::Mono, mono, mono_sizes);

    stbtt_PackEnd(&pack_ctx);
    return any;
}

bool UiRenderer::BakeFace(stbtt_pack_context& pack_ctx, Face face, const std::string& path,
                          const std::vector<float>& logical_sizes) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        std::fprintf(stderr, "[UiRenderer] font not found: %s\n", path.c_str());
        return false;
    }
    std::vector<unsigned char> ttf_data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    if (ttf_data.empty()) return false;

    stbtt_fontinfo font_info;
    int font_offset = stbtt_GetFontOffsetForIndex(ttf_data.data(), 0);
    if (font_offset < 0 || !stbtt_InitFont(&font_info, ttf_data.data(), font_offset)) {
        std::fprintf(stderr, "[UiRenderer] not a usable TrueType font (variable/WOFF files are not "
                             "supported - use the static .ttf): %s\n", path.c_str());
        return false;
    }

    auto filter_present = [&](const std::vector<int>& wanted) {
        std::vector<int> present;
        for (int cp : wanted) {
            if (stbtt_FindGlyphIndex(&font_info, cp) != 0) present.push_back(cp);
        }
        return present;
    };
    const std::vector<int> full_cps = filter_present(FullCodepoints());
    const std::vector<int> basic_cps = filter_present(BasicCodepoints());
    if (full_cps.empty()) return false;

    FaceData& data = faces_[static_cast<int>(face)];
    data.sizes.clear();

    int dropped = 0;
    for (float logical : logical_sizes) {
        std::vector<int> codepoints = logical >= type::kBasicFrom ? basic_cps : full_cps;
        SizeSet set;
        set.logical_size = logical;

        std::vector<stbtt_packedchar> chars(codepoints.size());
        stbtt_pack_range range{};
        range.font_size = STBTT_POINT_SIZE(logical * atlas_scale_);  // negative = em size in px
        range.first_unicode_codepoint_in_range = 0;
        range.array_of_unicode_codepoints = codepoints.data();
        range.num_chars = static_cast<int>(codepoints.size());
        range.chardata_for_range = chars.data();

        std::vector<stbrp_rect> rects(codepoints.size());
        int rect_count = stbtt_PackFontRangesGatherRects(&pack_ctx, &font_info, &range, 1, rects.data());
        stbtt_PackFontRangesPackRects(&pack_ctx, rects.data(), rect_count);
        stbtt_PackFontRangesRenderIntoRects(&pack_ctx, &font_info, &range, 1, rects.data());

        for (size_t i = 0; i < codepoints.size(); ++i) {
            if (rects[i].was_packed) {
                set.glyphs[static_cast<uint32_t>(codepoints[i])] = chars[i];
                static_bottom_ = std::max(static_bottom_, static_cast<int>(rects[i].y + rects[i].h));
            } else {
                ++dropped;
            }
        }
        data.sizes.push_back(std::move(set));
    }
    if (dropped > 0) {
        std::fprintf(stderr, "[UiRenderer] %d glyphs of %s didn't fit in the %dx%d atlas\n", dropped, path.c_str(),
                     atlas_size_, atlas_size_);
    }
    data.loaded = true;
    return true;
}

bool UiRenderer::HasFace(Face face) const {
    return faces_[static_cast<int>(face)].loaded;
}

// A face that failed to load aliases the Regular face (and Regular
// aliases whichever face did load), so callers never need to care.
const UiRenderer::FaceData& UiRenderer::FaceFor(Face face) const {
    const FaceData& wanted = faces_[static_cast<int>(face)];
    if (wanted.loaded) return wanted;
    const FaceData& regular = faces_[static_cast<int>(Face::Regular)];
    if (regular.loaded) return regular;
    for (const FaceData& f : faces_) {
        if (f.loaded) return f;
    }
    return wanted;
}

const UiRenderer::SizeSet* UiRenderer::FindSizeSet(const FaceData& data, float size) const {
    const SizeSet* best = nullptr;
    float best_diff = 1e9f;
    for (const SizeSet& s : data.sizes) {
        float diff = std::fabs(s.logical_size - size);
        if (diff < best_diff) {
            best_diff = diff;
            best = &s;
        }
    }
    return best;
}

// Finds `cp` in the primary face's baked set, then in the Regular
// face's. Returns a null glyph if neither has it (the caller then tries
// the lazy CJK fonts, then ReplacementGlyph).
UiRenderer::GlyphRef UiRenderer::FindGlyph(const SizeSet* primary, const SizeSet* fallback, uint32_t cp,
                                           float size) const {
    auto find_in = [&](const SizeSet* set) -> GlyphRef {
        if (!set) return {};
        auto it = set->glyphs.find(cp);
        if (it == set->glyphs.end()) return {};
        return GlyphRef{&it->second, size / set->logical_size};
    };
    GlyphRef g = find_in(primary);
    if (g.glyph) return g;
    if (fallback != primary) g = find_in(fallback);
    return g;
}

UiRenderer::GlyphRef UiRenderer::ReplacementGlyph(const SizeSet* primary, float size) const {
    if (!primary) return {};
    for (uint32_t c : {0xFFFDu, static_cast<uint32_t>('?')}) {
        auto it = primary->glyphs.find(c);
        if (it != primary->glyphs.end()) return GlyphRef{&it->second, size / primary->logical_size};
    }
    return {};
}

// ---------------------------------------------------------------------
// Lazy CJK glyphs
// ---------------------------------------------------------------------

bool UiRenderer::LoadDynFont(int index, const std::string& path) {
    DynFont& f = dyn_fonts_[index];
    f = DynFont{};
    std::ifstream file(path, std::ios::binary);
    if (!file) return false;
    f.data.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    if (f.data.empty()) return false;

    // For a .ttc collection pick the right member (JP = 0, SC = 2 in
    // Noto Sans CJK's ordering); a plain .ttf/.otf only has member 0.
    int member = 0;
    if (path.size() > 4 && path.compare(path.size() - 4, 4, ".ttc") == 0) member = (index == 0) ? 0 : 2;
    int offset = stbtt_GetFontOffsetForIndex(f.data.data(), member);
    if (offset < 0) offset = stbtt_GetFontOffsetForIndex(f.data.data(), 0);
    if (offset < 0 || !stbtt_InitFont(&f.info, f.data.data(), offset)) {
        std::fprintf(stderr, "[UiRenderer] couldn't parse CJK font %s\n", path.c_str());
        f = DynFont{};
        return false;
    }
    f.loaded = true;
    return true;
}

// Which CJK font draws `cp`: kana -> Japanese; Bopomofo -> Chinese;
// shared Han characters and punctuation -> the preferred one. Falls
// through to the other font if the first lacks the glyph.
int UiRenderer::PickDynFont(uint32_t cp) const {
    const bool kana = (cp >= 0x3040 && cp <= 0x30FF) || (cp >= 0x31F0 && cp <= 0x31FF) || (cp >= 0xFF66 && cp <= 0xFF9F);
    const bool bopomofo = cp >= 0x3100 && cp <= 0x312F;
    int order[2];
    if (kana) { order[0] = 0; order[1] = 1; }
    else if (bopomofo) { order[0] = 1; order[1] = 0; }
    else { order[0] = cjk_japanese_ ? 0 : 1; order[1] = 1 - order[0]; }
    for (int idx : order) {
        const DynFont& f = dyn_fonts_[idx];
        if (f.loaded && stbtt_FindGlyphIndex(&f.info, static_cast<int>(cp)) != 0) return idx;
    }
    return -1;
}

float UiRenderer::DynAdvance(uint32_t cp, float size) const {
    int fi = PickDynFont(cp);
    if (fi < 0) return -1.0f;
    uint64_t key = (static_cast<uint64_t>(fi) << 32) | cp;
    auto it = dyn_advance_em_.find(key);
    if (it == dyn_advance_em_.end()) {
        const DynFont& f = dyn_fonts_[fi];
        int adv = 0, lsb = 0;
        stbtt_GetCodepointHMetrics(&f.info, static_cast<int>(cp), &adv, &lsb);
        float em = static_cast<float>(adv) * stbtt_ScaleForMappingEmToPixels(&f.info, 1.0f);
        it = dyn_advance_em_.emplace(key, em).first;
    }
    return it->second * size * scale_;
}

void UiRenderer::ResetDynamicAtlas() {
    dyn_glyphs_.clear();
    dyn_x_ = 0;
    dyn_y_ = static_bottom_ + 2;
    dyn_row_h_ = 0;
}

// Rasterizes `cp` at the current physical size into the dynamic atlas
// region (1px transparent border so bilinear filtering can't bleed) and
// uploads just that rectangle to the GPU texture.
const UiRenderer::DynGlyph* UiRenderer::GetDynGlyph(uint32_t cp, float size) {
    int fi = PickDynFont(cp);
    if (fi < 0 || !font_texture_) return nullptr;

    const float px = size * scale_;
    const uint64_t key = (static_cast<uint64_t>(fi) << 60) | (static_cast<uint64_t>(std::lround(px * 8.0f)) << 32) | cp;
    auto found = dyn_glyphs_.find(key);
    if (found != dyn_glyphs_.end()) return &found->second;

    DynFont& f = dyn_fonts_[fi];
    const float s = stbtt_ScaleForMappingEmToPixels(&f.info, px);
    int x0, y0, x1, y1;
    stbtt_GetCodepointBitmapBox(&f.info, static_cast<int>(cp), s, s, &x0, &y0, &x1, &y1);
    const int w = x1 - x0, h = y1 - y0;
    int adv = 0, lsb = 0;
    stbtt_GetCodepointHMetrics(&f.info, static_cast<int>(cp), &adv, &lsb);

    DynGlyph g;
    g.advance = static_cast<float>(adv) * s;
    g.xoff = static_cast<float>(x0);
    g.yoff = static_cast<float>(y0);
    g.w = static_cast<float>(std::max(w, 0));
    g.h = static_cast<float>(std::max(h, 0));
    g.empty = w <= 0 || h <= 0;

    if (!g.empty) {
        const int pw = w + 2, ph = h + 2;
        const int limit = atlas_size_ - kWhiteMarginRows - 1;
        if (dyn_x_ + pw > atlas_size_) {
            dyn_y_ += dyn_row_h_;
            dyn_x_ = 0;
            dyn_row_h_ = 0;
        }
        if (dyn_y_ + ph > limit) {
            std::fprintf(stderr, "[UiRenderer] CJK glyph cache full - clearing it\n");
            ResetDynamicAtlas();
        }
        std::vector<uint8_t> padded(static_cast<size_t>(pw) * static_cast<size_t>(ph), 0);
        std::vector<uint8_t> bitmap(static_cast<size_t>(w) * static_cast<size_t>(h), 0);
        stbtt_MakeCodepointBitmap(&f.info, bitmap.data(), w, h, w, s, s, static_cast<int>(cp));
        for (int row = 0; row < h; ++row) {
            std::copy_n(bitmap.data() + static_cast<size_t>(row) * static_cast<size_t>(w), w,
                        padded.data() + static_cast<size_t>(row + 1) * static_cast<size_t>(pw) + 1);
        }

        WGPUTexelCopyTextureInfo dst{};
        dst.texture = font_texture_;
        dst.mipLevel = 0;
        dst.origin = WGPUOrigin3D{static_cast<uint32_t>(dyn_x_), static_cast<uint32_t>(dyn_y_), 0};
        dst.aspect = WGPUTextureAspect_All;
        WGPUTexelCopyBufferLayout layout{};
        layout.offset = 0;
        layout.bytesPerRow = static_cast<uint32_t>(pw);
        layout.rowsPerImage = static_cast<uint32_t>(ph);
        WGPUExtent3D extent{static_cast<uint32_t>(pw), static_cast<uint32_t>(ph), 1};
        wgpuQueueWriteTexture(queue_, &dst, padded.data(), padded.size(), &layout, &extent);

        const float inv = 1.0f / static_cast<float>(atlas_size_);
        g.u0 = static_cast<float>(dyn_x_ + 1) * inv;
        g.v0 = static_cast<float>(dyn_y_ + 1) * inv;
        g.u1 = static_cast<float>(dyn_x_ + 1 + w) * inv;
        g.v1 = static_cast<float>(dyn_y_ + 1 + h) * inv;
        dyn_x_ += pw;
        dyn_row_h_ = std::max(dyn_row_h_, ph);
    }
    return &dyn_glyphs_.emplace(key, g).first->second;
}

// ---------------------------------------------------------------------
// Vertex buffer / frame plumbing
// ---------------------------------------------------------------------

void UiRenderer::EnsureVertexCapacity(size_t vertex_count) {
    if (vertex_count <= vertex_buffer_capacity_) return;

    if (vertex_buffer_) {
        wgpuBufferRelease(vertex_buffer_);
        vertex_buffer_ = nullptr;
    }

    size_t new_capacity = std::max(vertex_count, vertex_buffer_capacity_ * 2);
    if (new_capacity < 8192) new_capacity = 8192;

    WGPUBufferDescriptor buffer_descriptor{};
    buffer_descriptor.nextInChain = nullptr;
    buffer_descriptor.label = ToStringView("NotesUiVertexBuffer");
    buffer_descriptor.usage = WGPUBufferUsage_Vertex | WGPUBufferUsage_CopyDst;
    buffer_descriptor.size = new_capacity * sizeof(Vertex);
    buffer_descriptor.mappedAtCreation = false;

    vertex_buffer_ = wgpuDeviceCreateBuffer(device_, &buffer_descriptor);
    vertex_buffer_capacity_ = new_capacity;
}

void UiRenderer::BeginFrame(uint32_t fb_width, uint32_t fb_height, float scale) {
    vertices_.clear();
    screen_width_ = fb_width > 0 ? static_cast<float>(fb_width) : 1.0f;
    screen_height_ = fb_height > 0 ? static_cast<float>(fb_height) : 1.0f;
    scale_ = scale > 0.1f ? scale : 1.0f;

    batches_.clear();
    current_image_ = -1;
    scissor_stack_.clear();
    scissor_stack_.push_back(ScissorRectPx{0, 0, fb_width, fb_height});
    current_batch_start_ = 0;
}

UiRenderer::ScissorRectPx UiRenderer::CurrentScissorRect() const {
    return scissor_stack_.back();
}

void UiRenderer::FlushBatch() {
    if (vertices_.size() > current_batch_start_) {
        Batch b;
        b.rect = CurrentScissorRect();
        b.vertex_start = current_batch_start_;
        b.vertex_count = vertices_.size() - current_batch_start_;
        b.image = current_image_;
        batches_.push_back(b);
    }
    current_batch_start_ = vertices_.size();
}

void UiRenderer::PushScissor(float x, float y, float w, float h) {
    FlushBatch();

    ScissorRectPx parent = scissor_stack_.back();
    float left = std::max(std::floor(x * scale_), static_cast<float>(parent.x));
    float top = std::max(std::floor(y * scale_), static_cast<float>(parent.y));
    float right = std::min(std::ceil((x + w) * scale_), static_cast<float>(parent.x + parent.w));
    float bottom = std::min(std::ceil((y + h) * scale_), static_cast<float>(parent.y + parent.h));

    ScissorRectPx clipped;
    clipped.x = static_cast<uint32_t>(std::max(0.0f, left));
    clipped.y = static_cast<uint32_t>(std::max(0.0f, top));
    clipped.w = static_cast<uint32_t>(std::max(0.0f, right - left));
    clipped.h = static_cast<uint32_t>(std::max(0.0f, bottom - top));
    scissor_stack_.push_back(clipped);
}

void UiRenderer::PopScissor() {
    FlushBatch();
    if (scissor_stack_.size() > 1) scissor_stack_.pop_back();
}

void UiRenderer::PushVertex(float px, float py, UiColor color, float u, float v, float lx, float ly, float hw,
                            float hh, float radius, float param, float kind) {
    // Physical pixels (top-left origin) -> NDC (Y flipped).
    float ndc_x = (px / screen_width_) * 2.0f - 1.0f;
    float ndc_y = 1.0f - (py / screen_height_) * 2.0f;
    vertices_.push_back(Vertex{ndc_x, ndc_y, color.r, color.g, color.b, color.a, u, v, lx, ly, hw, hh, radius,
                               param, kind});
}

void UiRenderer::PushAtlasQuad(float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1,
                               UiColor color, float shear, float baseline) {
    const float top = shear * (baseline - y0);
    const float bottom = shear * (baseline - y1);
    PushVertex(x0 + top, y0, color, u0, v0, 0, 0, 0, 0, 0, 0, 0);
    PushVertex(x1 + top, y0, color, u1, v0, 0, 0, 0, 0, 0, 0, 0);
    PushVertex(x0 + bottom, y1, color, u0, v1, 0, 0, 0, 0, 0, 0, 0);

    PushVertex(x1 + top, y0, color, u1, v0, 0, 0, 0, 0, 0, 0, 0);
    PushVertex(x1 + bottom, y1, color, u1, v1, 0, 0, 0, 0, 0, 0, 0);
    PushVertex(x0 + bottom, y1, color, u0, v1, 0, 0, 0, 0, 0, 0, 0);
}

// Emits one quad covering the shape (expanded by `expand` px on every
// side so the anti-aliased edge / shadow falloff isn't clipped).
void UiRenderer::PushShapeQuad(float cx, float cy, float hw, float hh, float radius, float param, float kind,
                               float expand, UiColor color) {
    float ex = hw + expand;
    float ey = hh + expand;
    float x0 = cx - ex, x1 = cx + ex, y0 = cy - ey, y1 = cy + ey;
    auto v = [&](float px, float py) {
        PushVertex(px, py, color, white_u_, white_v_, px - cx, py - cy, hw, hh, radius, param, kind);
    };
    v(x0, y0);
    v(x1, y0);
    v(x0, y1);

    v(x1, y0);
    v(x1, y1);
    v(x0, y1);
}

// ---------------------------------------------------------------------
// Shapes
// ---------------------------------------------------------------------

void UiRenderer::DrawRect(float x, float y, float w, float h, UiColor color) {
    if (w <= 0.0f || h <= 0.0f) return;
    // Snap to whole physical pixels so 1px lines stay crisp at any scale.
    float x0 = std::round(x * scale_);
    float y0 = std::round(y * scale_);
    float x1 = std::round((x + w) * scale_);
    float y1 = std::round((y + h) * scale_);
    if (x1 <= x0) x1 = x0 + 1.0f;
    if (y1 <= y0) y1 = y0 + 1.0f;
    PushAtlasQuad(x0, y0, x1, y1, white_u_, white_v_, white_u_, white_v_, color);
}

void UiRenderer::DrawRoundedRect(float x, float y, float w, float h, float radius, UiColor color) {
    if (w <= 0.0f || h <= 0.0f) return;
    float hw = w * scale_ * 0.5f;
    float hh = h * scale_ * 0.5f;
    float r = std::clamp(radius * scale_, 0.0f, std::min(hw, hh));
    PushShapeQuad((x + w * 0.5f) * scale_, (y + h * 0.5f) * scale_, hw, hh, r, 0.0f, 1.0f, 1.5f, color);
}

void UiRenderer::DrawRoundedRectOutline(float x, float y, float w, float h, float radius, float thickness,
                                        UiColor color) {
    if (w <= 0.0f || h <= 0.0f) return;
    float hw = w * scale_ * 0.5f;
    float hh = h * scale_ * 0.5f;
    float r = std::clamp(radius * scale_, 0.0f, std::min(hw, hh));
    PushShapeQuad((x + w * 0.5f) * scale_, (y + h * 0.5f) * scale_, hw, hh, r, thickness * scale_, 2.0f, 1.5f,
                  color);
}

void UiRenderer::DrawCircle(float cx, float cy, float radius, UiColor color) {
    DrawRoundedRect(cx - radius, cy - radius, radius * 2.0f, radius * 2.0f, radius, color);
}

void UiRenderer::DrawShadow(float x, float y, float w, float h, float radius, float blur, float dx, float dy,
                            UiColor color) {
    if (w <= 0.0f || h <= 0.0f) return;
    float hw = w * scale_ * 0.5f;
    float hh = h * scale_ * 0.5f;
    float r = std::clamp(radius * scale_, 0.0f, std::min(hw, hh));
    float b = std::max(blur * scale_, 1.0f);
    PushShapeQuad((x + w * 0.5f + dx) * scale_, (y + h * 0.5f + dy) * scale_, hw, hh, r, b, 3.0f, b + 2.0f, color);
}

// ---------------------------------------------------------------------
// Text
// ---------------------------------------------------------------------

void UiRenderer::DrawText(float x, float y, const std::string& text, UiColor color, float size, Face face,
                          bool italic) {
    if (text.empty()) return;
    if (font_loaded_) {
        DrawTextTTF(x, y, text, color, size, face, italic);
    } else {
        DrawTextBitmap(x, y, text, color, size);
    }
}

float UiRenderer::MeasureText(const std::string& text, float size, Face face) const {
    if (text.empty()) return 0.0f;
    return font_loaded_ ? MeasureTextTTF(text, size, face) : MeasureTextBitmap(text, size);
}

void UiRenderer::DrawTextTTF(float x, float y, const std::string& text, UiColor color, float size, Face face,
                             bool italic) {
    const float shear = italic ? 0.2f : 0.0f;
    const SizeSet* primary = FindSizeSet(FaceFor(face), size);
    if (!primary) return;
    const SizeSet* regular = FindSizeSet(FaceFor(Face::Regular), size);

    // Ratio between the current display scale and the scale the atlas
    // was baked for (1.0 unless the window moved to a different DPI).
    const float scale_fix = scale_ / atlas_scale_;
    const float inv_atlas = 1.0f / static_cast<float>(atlas_size_);

    // Space advance, used for codepoints that have no glyph at all.
    float space_advance = size * 0.3f * scale_;
    {
        auto it = primary->glyphs.find(0x20);
        if (it != primary->glyphs.end()) space_advance = it->second.xadvance * (size / primary->logical_size) * scale_fix;
    }

    float cursor = x * scale_;
    const float baseline = std::round((y + size * kBaselineRatio) * scale_);

    size_t pos = 0;
    while (pos < text.size()) {
        uint32_t cp = DecodeUtf8(text, pos);
        if (cp == '\t') cp = ' ';
        if (cp < 0x20 || IsZeroWidth(cp)) continue;

        GlyphRef g = FindGlyph(primary, regular, cp, size);
        if (!g.glyph) {
            // Not in the baked sets: try the lazy CJK fonts.
            if (const DynGlyph* dg = GetDynGlyph(cp, size)) {
                if (!dg->empty) {
                    float gx0 = std::floor(cursor + dg->xoff + 0.5f);
                    float gy0 = std::floor(baseline + dg->yoff + 0.5f);
                    PushAtlasQuad(gx0, gy0, gx0 + dg->w, gy0 + dg->h, dg->u0, dg->v0, dg->u1, dg->v1, color, shear, baseline);
                }
                cursor += dg->advance;
                continue;
            }
            g = ReplacementGlyph(primary, size);
        }
        if (!g.glyph) {
            cursor += space_advance;
            continue;
        }
        const stbtt_packedchar& b = *g.glyph;
        const float ratio = g.ratio * scale_fix;

        if (b.x1 > b.x0 && b.y1 > b.y0) {
            float gx0 = cursor + b.xoff * ratio;
            float gy0 = baseline + b.yoff * ratio;
            float gw = static_cast<float>(b.x1 - b.x0) * ratio;
            float gh = static_cast<float>(b.y1 - b.y0) * ratio;
            if (std::fabs(ratio - 1.0f) < 1e-3f) {
                // Exact 1:1 mapping from the atlas: snap to the pixel
                // grid so glyph edges land on texel edges (sharp text).
                gx0 = std::floor(gx0 + 0.5f);
                gy0 = std::floor(gy0 + 0.5f);
            }
            PushAtlasQuad(gx0, gy0, gx0 + gw, gy0 + gh, static_cast<float>(b.x0) * inv_atlas,
                          static_cast<float>(b.y0) * inv_atlas, static_cast<float>(b.x1) * inv_atlas,
                          static_cast<float>(b.y1) * inv_atlas, color, shear, baseline);
        }
        cursor += b.xadvance * ratio;
    }
}

float UiRenderer::MeasureTextTTF(const std::string& text, float size, Face face) const {
    const SizeSet* primary = FindSizeSet(FaceFor(face), size);
    if (!primary) return 0.0f;
    const SizeSet* regular = FindSizeSet(FaceFor(Face::Regular), size);
    const float scale_fix = scale_ / atlas_scale_;

    float space_advance = size * 0.3f * scale_;
    {
        auto it = primary->glyphs.find(0x20);
        if (it != primary->glyphs.end()) space_advance = it->second.xadvance * (size / primary->logical_size) * scale_fix;
    }

    float width = 0.0f;  // physical px
    size_t pos = 0;
    while (pos < text.size()) {
        uint32_t cp = DecodeUtf8(text, pos);
        if (cp == '\t') cp = ' ';
        if (cp < 0x20 || IsZeroWidth(cp)) continue;
        GlyphRef g = FindGlyph(primary, regular, cp, size);
        if (g.glyph) {
            width += g.glyph->xadvance * g.ratio * scale_fix;
            continue;
        }
        float dyn = DynAdvance(cp, size);
        if (dyn >= 0.0f) {
            width += dyn;
            continue;
        }
        g = ReplacementGlyph(primary, size);
        width += g.glyph ? g.glyph->xadvance * g.ratio * scale_fix : space_advance;
    }
    return width / scale_;
}

float UiRenderer::GlyphAdvance(uint32_t cp, float size, Face face) const {
    if (cp == '\t') cp = ' ';
    if (cp < 0x20 || IsZeroWidth(cp)) return 0.0f;
    if (!font_loaded_) return 6.0f * (size / 9.0f);
    const SizeSet* primary = FindSizeSet(FaceFor(face), size);
    if (!primary) return 0.0f;
    const SizeSet* regular = FindSizeSet(FaceFor(Face::Regular), size);
    const float scale_fix = scale_ / atlas_scale_;
    GlyphRef g = FindGlyph(primary, regular, cp, size);
    if (g.glyph) return g.glyph->xadvance * g.ratio * scale_fix / scale_;
    const float dyn = DynAdvance(cp, size);
    if (dyn >= 0.0f) return dyn / scale_;
    g = ReplacementGlyph(primary, size);
    if (g.glyph) return g.glyph->xadvance * g.ratio * scale_fix / scale_;
    return size * 0.3f;
}

// ---------------------------------------------------------------------
// Images
// ---------------------------------------------------------------------

UiRenderer::ImageId UiRenderer::CreateImage(const uint8_t* rgba, int width, int height) {
    if (!rgba || width <= 0 || height <= 0 || !device_) return -1;
    ImageData img;

    WGPUTextureDescriptor td{};
    td.label = ToStringView("NotesImage");
    td.usage = WGPUTextureUsage_TextureBinding | WGPUTextureUsage_CopyDst;
    td.dimension = WGPUTextureDimension_2D;
    td.size = WGPUExtent3D{static_cast<uint32_t>(width), static_cast<uint32_t>(height), 1};
    td.format = WGPUTextureFormat_RGBA8Unorm;
    td.mipLevelCount = 1;
    td.sampleCount = 1;
    img.texture = wgpuDeviceCreateTexture(device_, &td);
    if (!img.texture) return -1;

    WGPUTexelCopyTextureInfo dst{};
    dst.texture = img.texture;
    dst.aspect = WGPUTextureAspect_All;
    WGPUTexelCopyBufferLayout layout{};
    layout.bytesPerRow = static_cast<uint32_t>(width) * 4u;
    layout.rowsPerImage = static_cast<uint32_t>(height);
    WGPUExtent3D extent{static_cast<uint32_t>(width), static_cast<uint32_t>(height), 1};
    wgpuQueueWriteTexture(queue_, &dst, rgba, static_cast<size_t>(width) * static_cast<size_t>(height) * 4u, &layout,
                          &extent);

    WGPUTextureViewDescriptor vd{};
    vd.label = ToStringView("NotesImageView");
    vd.format = WGPUTextureFormat_RGBA8Unorm;
    vd.dimension = WGPUTextureViewDimension_2D;
    vd.mipLevelCount = 1;
    vd.arrayLayerCount = 1;
    vd.aspect = WGPUTextureAspect_All;
    img.view = wgpuTextureCreateView(img.texture, &vd);

    WGPUBindGroupEntry entries[2]{};
    entries[0].binding = 0;
    entries[0].textureView = img.view;
    entries[1].binding = 1;
    entries[1].sampler = font_sampler_;
    WGPUBindGroupDescriptor bd{};
    bd.label = ToStringView("NotesImageBindGroup");
    bd.layout = bind_group_layout_;
    bd.entryCount = 2;
    bd.entries = entries;
    img.bind_group = img.view ? wgpuDeviceCreateBindGroup(device_, &bd) : nullptr;
    img.alive = img.bind_group != nullptr;
    if (!img.alive) {
        if (img.view) wgpuTextureViewRelease(img.view);
        wgpuTextureRelease(img.texture);
        return -1;
    }

    for (size_t i = 0; i < images_.size(); ++i) {
        if (!images_[i].alive && !images_[i].texture) {
            images_[i] = img;
            return static_cast<int>(i);
        }
    }
    images_.push_back(img);
    return static_cast<int>(images_.size() - 1);
}

void UiRenderer::DestroyImage(ImageId id) {
    if (id < 0 || id >= static_cast<int>(images_.size()) || !images_[static_cast<size_t>(id)].alive) return;
    // A frame being built may still reference the image: close the open batch first and drop any queued
    // batches that point at it, so the (already released) bind group is never submitted.
    FlushBatch();
    for (Batch& b : batches_) if (b.image == id) b.vertex_count = 0;
    ImageData& img = images_[static_cast<size_t>(id)];
    wgpuBindGroupRelease(img.bind_group);
    wgpuTextureViewRelease(img.view);
    wgpuTextureRelease(img.texture);
    img = ImageData{};
}

void UiRenderer::DrawImage(ImageId id, float x, float y, float w, float h, UiColor tint) {
    if (id < 0 || id >= static_cast<int>(images_.size()) || !images_[static_cast<size_t>(id)].alive) return;
    if (w <= 0.0f || h <= 0.0f) return;
    FlushBatch();
    current_image_ = id;
    const float x0 = x * scale_, y0 = y * scale_, x1 = (x + w) * scale_, y1 = (y + h) * scale_;
    PushVertex(x0, y0, tint, 0, 0, 0, 0, 0, 0, 0, 0, 4);
    PushVertex(x1, y0, tint, 1, 0, 0, 0, 0, 0, 0, 0, 4);
    PushVertex(x0, y1, tint, 0, 1, 0, 0, 0, 0, 0, 0, 4);
    PushVertex(x1, y0, tint, 1, 0, 0, 0, 0, 0, 0, 0, 4);
    PushVertex(x1, y1, tint, 1, 1, 0, 0, 0, 0, 0, 0, 4);
    PushVertex(x0, y1, tint, 0, 1, 0, 0, 0, 0, 0, 0, 4);
    FlushBatch();
    current_image_ = -1;
}

void UiRenderer::DrawTriangle(float x0, float y0, float x1, float y1, float x2, float y2, UiColor c) {
    DrawTriangleGradient(x0, y0, c, x1, y1, c, x2, y2, c);
}
void UiRenderer::DrawTriangleGradient(float x0, float y0, UiColor c0, float x1, float y1, UiColor c1, float x2, float y2, UiColor c2) {
    PushVertex(x0 * scale_, y0 * scale_, c0, white_u_, white_v_, 0, 0, 0, 0, 0, 0, 0);
    PushVertex(x1 * scale_, y1 * scale_, c1, white_u_, white_v_, 0, 0, 0, 0, 0, 0, 0);
    PushVertex(x2 * scale_, y2 * scale_, c2, white_u_, white_v_, 0, 0, 0, 0, 0, 0, 0);
}
void UiRenderer::DrawLine(float x0, float y0, float x1, float y1, float width, UiColor c) {
    float dx = x1 - x0, dy = y1 - y0;
    float len = std::sqrt(dx * dx + dy * dy);
    if (len < 1e-4f) return;
    const float px = 1.0f / scale_;                      // one physical pixel in logical units
    float hw = std::fmax(width, px) * 0.5f;
    float nx = -dy / len, ny = dx / len;
    UiColor edge = c; edge.a = 0.0f;
    auto V = [&](float x, float y, UiColor col) { PushVertex(x * scale_, y * scale_, col, white_u_, white_v_, 0, 0, 0, 0, 0, 0, 0); };
    // core strip
    float ax = nx * hw, ay = ny * hw;
    V(x0 + ax, y0 + ay, c); V(x1 + ax, y1 + ay, c); V(x0 - ax, y0 - ay, c);
    V(x1 + ax, y1 + ay, c); V(x1 - ax, y1 - ay, c); V(x0 - ax, y0 - ay, c);
    // feathered fringes (one pixel wide) on both sides
    float bx = nx * (hw + px), by = ny * (hw + px);
    V(x0 + ax, y0 + ay, c); V(x1 + ax, y1 + ay, c); V(x0 + bx, y0 + by, edge);
    V(x1 + ax, y1 + ay, c); V(x1 + bx, y1 + by, edge); V(x0 + bx, y0 + by, edge);
    V(x0 - ax, y0 - ay, c); V(x1 - ax, y1 - ay, c); V(x0 - bx, y0 - by, edge);
    V(x1 - ax, y1 - ay, c); V(x1 - bx, y1 - by, edge); V(x0 - bx, y0 - by, edge);
}
void UiRenderer::DrawImageTriangles(int image, const ImageVertex* v, int count) {
    if (image < 0 || image >= static_cast<int>(images_.size()) || !images_[static_cast<size_t>(image)].alive || count < 3) return;
    FlushBatch();
    current_image_ = image;
    for (int i = 0; i < count; ++i) PushVertex(v[i].x * scale_, v[i].y * scale_, v[i].color, v[i].u, v[i].v, 0, 0, 0, 0, 0, 0, 4);
    FlushBatch();
    current_image_ = -1;
}

// Bitmap fallback: maps the requested font size onto the 5x7 font
// (a glyph cell is 6 units wide, 7 tall; 9 units ~ one em).
void UiRenderer::DrawTextBitmap(float x, float y, const std::string& text, UiColor color, float size) {
    const float unit = size / 9.0f;
    float cursor_x = x;
    const float top = y + (size - 7.0f * unit) * 0.5f;
    size_t pos = 0;
    while (pos < text.size()) {
        uint32_t cp = DecodeUtf8(text, pos);
        const Glyph5x7* glyph = (cp >= 0x20 && cp <= 0x7E) ? FindGlyph5x7(static_cast<char>(cp)) : nullptr;
        if (glyph) {
            for (int row = 0; row < 7; ++row) {
                uint8_t bits = glyph->rows[row];
                for (int col = 0; col < 5; ++col) {
                    if (bits & (0x10 >> col)) {
                        DrawRect(cursor_x + static_cast<float>(col) * unit, top + static_cast<float>(row) * unit, unit,
                                 unit, color);
                    }
                }
            }
        }
        cursor_x += 6.0f * unit;
    }
}

float UiRenderer::MeasureTextBitmap(const std::string& text, float size) const {
    const float unit = size / 9.0f;
    size_t count = 0;
    size_t pos = 0;
    while (pos < text.size()) {
        DecodeUtf8(text, pos);
        ++count;
    }
    return static_cast<float>(count) * 6.0f * unit;
}

// ---------------------------------------------------------------------
// Submission
// ---------------------------------------------------------------------

void UiRenderer::EndFrame(WGPURenderPassEncoder pass) {
    FlushBatch();

    if (scissor_stack_.size() != 1) {
        std::fprintf(stderr,
                     "[UiRenderer] scissor stack depth %zu at EndFrame (expected 1) - "
                     "a PushScissor is missing its PopScissor\n",
                     scissor_stack_.size());
    }

    if (vertices_.empty()) return;

    EnsureVertexCapacity(vertices_.size());

    size_t upload_size = vertices_.size() * sizeof(Vertex);
    wgpuQueueWriteBuffer(queue_, vertex_buffer_, 0, vertices_.data(), upload_size);

    wgpuRenderPassEncoderSetPipeline(pass, pipeline_);
    wgpuRenderPassEncoderSetVertexBuffer(pass, 0, vertex_buffer_, 0, upload_size);
    int bound_image = -2;

    // One SetScissorRect + Draw per batch. Each rect is clamped against
    // this frame's size right before the call: an out-of-bounds or
    // zero-area scissor is a WebGPU validation error that doesn't fail
    // where it happens - it silently poisons the whole command encoder.
    const uint32_t frame_w = static_cast<uint32_t>(screen_width_);
    const uint32_t frame_h = static_cast<uint32_t>(screen_height_);
    for (const Batch& batch : batches_) {
        uint32_t sx = std::min(batch.rect.x, frame_w);
        uint32_t sy = std::min(batch.rect.y, frame_h);
        uint32_t max_w = frame_w > sx ? frame_w - sx : 0;
        uint32_t max_h = frame_h > sy ? frame_h - sy : 0;
        uint32_t sw = std::min(batch.rect.w, max_w);
        uint32_t sh = std::min(batch.rect.h, max_h);
        if (sw == 0 || sh == 0) continue;

        size_t total = vertices_.size();
        if (batch.vertex_start > total) continue;
        size_t draw_count = std::min(batch.vertex_count, total - batch.vertex_start);
        if (draw_count == 0) continue;

        if (batch.image != bound_image) {
            WGPUBindGroup bg = font_bind_group_;
            if (batch.image >= 0 && batch.image < static_cast<int>(images_.size()) &&
                images_[static_cast<size_t>(batch.image)].alive) {
                bg = images_[static_cast<size_t>(batch.image)].bind_group;
            } else if (batch.image >= 0) {
                continue;  // the image was destroyed after this batch was queued
            }
            wgpuRenderPassEncoderSetBindGroup(pass, 0, bg, 0, nullptr);
            bound_image = batch.image;
        }
        wgpuRenderPassEncoderSetScissorRect(pass, sx, sy, sw, sh);
        wgpuRenderPassEncoderDraw(pass, static_cast<uint32_t>(draw_count), 1,
                                  static_cast<uint32_t>(batch.vertex_start), 0);
    }
}

}  // namespace nt
