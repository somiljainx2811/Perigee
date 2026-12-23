#include "studio/studio.h"

#include <cstdio>
#include <cstdlib>
#include <fstream>

#include "studio/earth_mask.h"

namespace nt::studio {

namespace {
constexpr uint32_t kDockId = 0xD0C0D0C0u, kDivId = 0xD1D1D1D1u;
constexpr float kTop = 36.0f, kStatus = 22.0f, kHeader = 26.0f;

std::vector<uint8_t> DecodeB64(const char* s) {
    static int T[256]; static bool init = false;
    if (!init) { for (int i = 0; i < 256; ++i) T[i] = -1; const char* a = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"; for (int i = 0; i < 64; ++i) T[static_cast<uint8_t>(a[i])] = i; init = true; }
    std::vector<uint8_t> out;
    int val = 0, bits = -8;
    for (; *s; ++s) {
        int d = T[static_cast<uint8_t>(*s)];
        if (d < 0) continue;
        val = (val << 6) + d; bits += 6;
        if (bits >= 0) { out.push_back(static_cast<uint8_t>((val >> bits) & 0xFF)); bits -= 8; }
    }
    return out;
}
float Hash2(int x, int y) { uint32_t h = static_cast<uint32_t>(x) * 374761393u + static_cast<uint32_t>(y) * 668265263u; h = (h ^ (h >> 13)) * 1274126177u; return ((h ^ (h >> 16)) & 0xFFFF) / 65535.0f; }
float Noise(float x, float y) {
    int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
    float fx = x - ix, fy = y - iy; fx = fx * fx * (3 - 2 * fx); fy = fy * fy * (3 - 2 * fy);
    float a = Hash2(ix, iy), b = Hash2(ix + 1, iy), c = Hash2(ix, iy + 1), d = Hash2(ix + 1, iy + 1);
    return a + (b - a) * fx + (c - a) * fy + (a - b - c + d) * fx * fy;
}
}  // namespace

Studio::Studio() { mission = std::make_unique<sc::Mission>(); }

void Studio::Init(UiRenderer& r, const std::string& layout_path) {
    path_ = layout_path;
    sh.r = &r;
    sh.copy = copy;
    ui.copy = copy;
    // ---- Earth texture from the embedded land mask
    auto bits = DecodeB64(EarthMaskB64());
    sh.land.assign(kMaskW * kMaskH, 0);
    for (int i = 0; i < kMaskW * kMaskH; ++i) if (static_cast<size_t>(i / 8) < bits.size()) sh.land[i] = (bits[i / 8] >> (7 - (i % 8))) & 1;
    std::vector<uint8_t> rgba(kMaskW * kMaskH * 4);
    for (int y = 0; y < kMaskH; ++y) {
        float lat = 90.0f - (y + 0.5f) * 180.0f / kMaskH;
        for (int x = 0; x < kMaskW; ++x) {
            bool land = sh.land[y * kMaskW + x];
            int near_land = 0;
            for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) { int xx = (x + dx + kMaskW) % kMaskW, yy = std::clamp(y + dy, 0, kMaskH - 1); near_land += sh.land[yy * kMaskW + xx]; }
            float n1 = Noise(x * 0.09f, y * 0.09f), n2 = Noise(x * 0.35f, y * 0.35f);
            float al = std::fabs(lat);
            float R, G, B;
            if (land) {
                float desert = std::clamp(1.0f - std::fabs(al - 24.0f) / 12.0f, 0.0f, 1.0f) * (0.4f + 0.6f * n1);
                float forest = std::clamp(1.0f - al / 70.0f, 0.0f, 1.0f);
                R = 0.16f + 0.10f * n2 + desert * 0.42f; G = 0.34f + 0.10f * n2 + desert * 0.20f - (1 - forest) * 0.06f; B = 0.14f + 0.05f * n2 + desert * 0.06f;
                float mt = std::clamp((n1 - 0.55f) * 2.5f, 0.0f, 1.0f); R += mt * 0.22f; G += mt * 0.18f; B += mt * 0.15f;
                if (al > 62.0f) { float ice = std::clamp((al - 62.0f) / 10.0f, 0.0f, 1.0f); R = R + (0.92f - R) * ice; G = G + (0.94f - G) * ice; B = B + (0.97f - B) * ice; }
            } else {
                float shelf = near_land > 0 ? 0.10f + near_land * 0.006f : 0.0f;
                R = 0.02f + shelf * 0.4f; G = 0.09f + 0.03f * n2 + shelf * 0.9f; B = 0.24f + 0.05f * n2 + shelf * 0.9f;
                if (al > 74.0f) { float ice = std::clamp((al - 74.0f) / 6.0f, 0.0f, 1.0f) * (0.6f + 0.4f * n2); R += (0.88f - R) * ice; G += (0.92f - G) * ice; B += (0.96f - B) * ice; }
            }
            uint8_t* p = &rgba[(y * kMaskW + x) * 4];
            p[0] = static_cast<uint8_t>(std::clamp(R, 0.0f, 1.0f) * 255); p[1] = static_cast<uint8_t>(std::clamp(G, 0.0f, 1.0f) * 255);
            p[2] = static_cast<uint8_t>(std::clamp(B, 0.0f, 1.0f) * 255); p[3] = 255;
        }
    }
    sh.earth_img = r.CreateImage(rgba.data(), kMaskW, kMaskH);

    BuildPresets();
    // saved layout?
    std::ifstream f(path_);
    if (f) {
        try {
            nlohmann::json j; f >> j;
            if (j.value("version", 0) == 2 && j.contains("workspaces")) {
                std::vector<std::unique_ptr<Workspace>> loaded;
                for (auto& jw : j["workspaces"]) {
                    auto w = std::make_unique<Workspace>();
                    w->name = jw.value("name", "Workspace");
                    w->root = w->NodeFromJson(jw["root"], nullptr);
                    if (!w->root) throw std::runtime_error("bad layout");
                    loaded.push_back(std::move(w));
                }
                if (!loaded.empty()) { ws = std::move(loaded); cur = std::clamp(j.value("current", 0), 0, static_cast<int>(ws.size()) - 1); }
            }
        } catch (...) { BuildPresets(); }
    }
    if (const char* e = std::getenv("PERIGEE_WORKSPACE")) cur = std::clamp(std::atoi(e), 0, static_cast<int>(ws.size()) - 1);
    if (const char* e = std::getenv("PERIGEE_SPEED")) mission->speed = std::clamp(std::atof(e), 0.1, 1000.0);
    mission->running = auto_run;
}

void Studio::Save() {
    nlohmann::json j; j["version"] = 2; j["current"] = cur;
    for (auto& w : ws) { nlohmann::json jw; jw["name"] = w->name; jw["root"] = w->NodeToJson(w->root.get()); j["workspaces"].push_back(jw); }
    std::ofstream(path_) << j.dump(1);
}

// ------------------------------------------------------------------------------------ presets
void Studio::BuildPresets() {
    ws.clear();
    auto make = [&](const char* name, Editor first) { auto w = std::make_unique<Workspace>(); w->name = name; w->root = Workspace::Leaf(w->NewArea(first)); return w; };
    auto graph = [](Area* a, std::vector<int> ch, float win = 120) { a->st.channels = std::move(ch); a->st.window = win; };
    using namespace sc::ground;
    {   // 1. Mission control
        auto w = make("Mission Control", Editor::Viewport);
        Node* root = w->root.get();
        Node* right = w->SplitNode(root, true, 0.68f, Editor::Attitude);               // root: [viewport | attitude]
        Node* vp = root->a.get();
        w->SplitNode(vp, false, 0.60f, Editor::Graph);                                    // viewport / graph
        Node* g = vp->b.get();
        graph(g->area, {C_ATT_ERR, C_EST_ERR}, 300);
        Node* cons = w->SplitNode(g, true, 0.5f, Editor::Console);
        (void)cons;
        w->SplitNode(right, false, 0.50f, Editor::Command);
        ws.push_back(std::move(w));
    }
    {   // 2. Attitude & GNC
        auto w = make("Attitude & GNC", Editor::Graph);
        Node* root = w->root.get();
        graph(root->area, {C_ATT_ERR, C_EST_ERR, C_TRUE_ERR}, 300);
        w->SplitNode(root, true, 0.62f, Editor::Viewport);
        Node* left = root->a.get();
        Node* gb = w->SplitNode(left, false, 0.5f, Editor::Graph);
        graph(gb->area, {C_BX, C_BY, C_BZ}, 600);
        Node* right = root->b.get();
        right->area->st.view_mode = 1;
        w->SplitNode(right, false, 0.55f, Editor::Attitude);
        Node* rb = right->b.get();
        w->SplitNode(rb, false, 0.5f, Editor::Graph);
        graph(rb->b->area, {C_RWX, C_RWY, C_RWZ}, 600);
        ws.push_back(std::move(w));
    }
    {   // 3. Orbit & operations
        auto w = make("Orbit & Operations", Editor::GroundTrack);
        Node* root = w->root.get();
        w->SplitNode(root, true, 0.62f, Editor::Viewport);
        Node* left = root->a.get();
        w->SplitNode(left, false, 0.56f, Editor::Planner);
        Node* right = root->b.get();
        w->SplitNode(right, false, 0.80f, Editor::Timeline);
        ws.push_back(std::move(w));
    }
    {   // 4. Hardware in the loop
        auto w = make("Hardware-in-the-Loop", Editor::Link);
        Node* root = w->root.get();
        w->SplitNode(root, true, 0.34f, Editor::Console);
        Node* right = root->b.get();
        Node* top = right;
        w->SplitNode(top, false, 0.5f, Editor::Diagnostics);
        Node* g = top->a.get();
        g->area->type = Editor::Graph;
        graph(g->area, {C_LOOP_US, C_CPU}, 120);
        Node* gl = w->SplitNode(g, true, 0.5f, Editor::Graph);
        graph(gl->area, {C_ATT_ERR, C_EST_ERR}, 120);
        w->SplitNode(root->a.get(), false, 0.52f, Editor::Command);
        ws.push_back(std::move(w));
    }
    {   // 5. Validation
        auto w = make("Validation", Editor::Validation);
        Node* root = w->root.get();
        w->SplitNode(root, true, 0.58f, Editor::Graph);
        Node* right = root->b.get();
        graph(right->area, {C_ATT_ERR, C_EST_ERR, C_TRUE_ERR}, 300);
        Node* rb = w->SplitNode(right, false, 0.5f, Editor::Injection);
        (void)rb;
        Node* inj = right->b.get();
        w->SplitNode(inj, true, 0.5f, Editor::Faults);
        ws.push_back(std::move(w));
    }
    {   // 6. Engineering
        auto w = make("Engineering", Editor::Properties);
        Node* root = w->root.get();
        w->SplitNode(root, true, 0.36f, Editor::Command);
        Node* mid = root->b.get();
        w->SplitNode(mid, true, 0.5f, Editor::Faults);
        w->SplitNode(root->a.get(), false, 0.5f, Editor::Injection);
        ws.push_back(std::move(w));
    }
    cur = 0;
}
void Studio::ResetLayouts() { BuildPresets(); }

// ------------------------------------------------------------------------------------ frame
void Studio::TrackTrail() {
    double t = mission->time();
    if (t < sh.trail_t) { sh.trail.clear(); sh.trail_t = -1e9; }
    if (t - sh.trail_t >= 15.0) {
        sh.trail.push_back({t, mission->world.truth.jd, mission->world.truth.r});
        sh.trail_t = t;
        if (sh.trail.size() > 700) sh.trail.pop_front();
    }
}

void Studio::Key(int key, int mods) {
    if (ui.TextFocused()) { ui.OnKey(key, mods); return; }
    if ((mods & GLFW_MOD_CONTROL) && key == GLFW_KEY_SPACE && hover_area_ >= 0) {
        Workspace& w = *ws[cur];
        w.maximized = (w.maximized == hover_area_) ? -1 : hover_area_;
    }
    if (key == GLFW_KEY_SPACE && !(mods & GLFW_MOD_CONTROL)) mission->running = !mission->running;
    if (key == GLFW_KEY_ESCAPE) { ws[cur]->maximized = -1; }
}

void Studio::Frame(UiRenderer& r, const UiInput& in, double wheel, float dt) {
    fps_acc_ += dt; ++fps_n_;
    if (fps_acc_ > 0.5f) { sh.fps = fps_n_ / fps_acc_; fps_acc_ = 0; fps_n_ = 0; }
    theme.Update(dt);
    autosave_t_ += dt;
    if (autosave_t_ > 5.0f && ui.active == 0) { autosave_t_ = 0; Save(); }
    mission->Advance(dt, 7.0);
    TrackTrail();
    sh.cursor = 0;

    ui.Begin(&r, &theme.Current(), in, static_cast<float>(wheel), dt);
    const float W = r.width(), H = r.height();
    if (W < 320 || H < 220) { r.DrawRect(0, 0, W, H, ui.P->bg); ui.End(); return; }   // minimised / degenerate window
    // background
    r.DrawRect(0, 0, W, H, ui.P->bg);
    Rect top{0, 0, W, kTop}, status{0, H - kStatus, W, kStatus};
    region_ = {4, kTop + 2, W - 8, H - kTop - kStatus - 6};
    Workspace& w = *ws[cur];
    if (w.maximized >= 0 && !w.FindLeaf(w.maximized)) w.maximized = -1;

    HandleDividers(w);
    if (w.maximized < 0) w.Layout(region_);
    hover_area_ = -1;

    if (w.maximized >= 0) {
        Node* leaf = w.FindLeaf(w.maximized);
        leaf->rect = region_;
        DrawArea(w, leaf, true);
    } else DrawTree(w, w.root.get());

    HandleDock(w, region_);
    ApplyPending(w);
    TopBar(top);
    StatusBar(status);
    ui.End();
}

void Studio::HandleDividers(Workspace& w) {
    if (w.maximized >= 0) return;
    const UiInput& in = ui.in;
    if (drag_div_ && ui.active == kDivId) {
        if (in.mouse_down) {
            Node* n = drag_div_;
            const Rect& r = n->rect;
            if (n->vertical_divider) n->ratio = (in.mouse_x - r.x - Workspace::kGap * 0.5f) / std::max(1.0f, r.w - Workspace::kGap);
            else n->ratio = (in.mouse_y - r.y - Workspace::kGap * 0.5f) / std::max(1.0f, r.h - Workspace::kGap);
            n->ratio = std::clamp(n->ratio, 0.04f, 0.96f);
            sh.cursor = n->vertical_divider ? 1 : 2;
        } else { drag_div_ = nullptr; ui.active = 0; }
        return;
    }
    if (ui.active != 0 || ui.PopupOpen()) return;
    w.ForEachSplit(w.root.get(), [&](Node* n) {
        Rect d = w.DividerRect(n);
        Rect hit = n->vertical_divider ? Rect{d.x - 3, d.y, d.w + 6, d.h} : Rect{d.x, d.y - 3, d.w, d.h + 6};
        if (hit.Contains(in.mouse_x, in.mouse_y)) {
            sh.cursor = n->vertical_divider ? 1 : 2;
            if (in.pressed) { drag_div_ = n; ui.active = kDivId; }
        }
    });
}

void Studio::DrawTree(Workspace& w, Node* n) {
    if (n->leaf()) { DrawArea(w, n, false); return; }
    DrawTree(w, n->a.get());
    DrawTree(w, n->b.get());
    Rect d = w.DividerRect(n);
    bool hot = drag_div_ == n || (d.Inset(-3, -3).Contains(ui.in.mouse_x, ui.in.mouse_y) && !ui.PopupOpen() && ui.active == 0);
    if (hot) ui.Fill(n->vertical_divider ? Rect{d.x + 1, d.y, d.w - 2, d.h} : Rect{d.x, d.y + 1, d.w, d.h - 2}, A(ui.P->accent, 0.8f), 1);
}

void Studio::DrawArea(Workspace& w, Node* leaf, bool maximized) {
    Area& a = *leaf->area;
    const Rect rc = leaf->rect;
    const theme::Palette& P = *ui.P;
    if (rc.Contains(ui.in.mouse_x, ui.in.mouse_y)) hover_area_ = a.id;
    ui.Fill(rc, P.surface, 6);
    ui.Stroke(rc, P.border_soft, 6);
    Rect hdr{rc.x, rc.y, rc.w, kHeader};
    ui.Fill({rc.x + 1, rc.y + 1, rc.w - 2, kHeader - 1}, P.surface_alt, 5);
    ui.PushId(static_cast<uint32_t>(a.id * 7919 + 13));
    // grip (drag handle) + editor dropdown
    Rect grip{rc.x + 2, rc.y + 1, 18, kHeader - 1};
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 2; ++j) ui.r->DrawCircle(grip.x + 6 + j * 5, grip.y + 8 + i * 5, 1.1f, A(P.text_muted, 0.7f));
    std::vector<std::string> names;
    for (int i = 0; i < static_cast<int>(Editor::kCount); ++i) names.push_back(EditorName(static_cast<Editor>(i)));
    Rect dd{rc.x + 22, rc.y + 2, std::min(176.0f, rc.w - 120), kHeader - 4};
    int sel = ui.Dropdown(dd, names, static_cast<int>(a.type), "ed");
    if (sel != static_cast<int>(a.type)) a.type = static_cast<Editor>(sel);
    // header buttons (right aligned): split |, split -, maximize, close
    float bx = rc.r() - 4;
    auto hb = [&](int kind, const char* tip) {
        (void)tip;
        bx -= 22;
        Rect b{bx, rc.y + 3, 20, kHeader - 6};
        uint32_t id = ui.Id(std::string("hb") + static_cast<char>('a' + kind));
        bool hot = ui.Hot(b, id);
        if (hot && ui.in.pressed) ui.active = id;
        bool clicked = ui.active == id && ui.in.clicked && hot;
        if (hot) ui.Fill(b, kind == 3 ? A(P.danger, 0.8f) : P.surface_hover, 4);
        UiColor c = hot && kind == 3 ? Rgb(1, 1, 1) : P.text_muted;
        float cx = b.cx(), cy = b.cy();
        switch (kind) {
            case 0: ui.Stroke({cx - 5.5f, cy - 5, 11, 10}, c, 1.5f, 1.2f); ui.r->DrawLine(cx, cy - 5, cx, cy + 5, 1.2f, c); break;        // split left|right
            case 1: ui.Stroke({cx - 5.5f, cy - 5, 11, 10}, c, 1.5f, 1.2f); ui.r->DrawLine(cx - 5, cy, cx + 5, cy, 1.2f, c); break;        // split top/bottom
            case 2: ui.Stroke({cx - 5, cy - 5, 10, 10}, c, 1.5f, maximized ? 2.0f : 1.2f); break;
            default: ui.r->DrawLine(cx - 4.5f, cy - 4.5f, cx + 4.5f, cy + 4.5f, 1.4f, c); ui.r->DrawLine(cx - 4.5f, cy + 4.5f, cx + 4.5f, cy - 4.5f, 1.4f, c); break;
        }
        return clicked;
    };
    bool do_close = hb(3, "close"), do_max = hb(2, "maximize"), do_sh = hb(1, "split horizontal"), do_sv = hb(0, "split vertical");
    // drag handle: grip + free header space
    Rect drag_zone{dd.r() + 4, rc.y + 1, std::max(0.0f, bx - dd.r() - 8), kHeader - 1};
    {
        uint32_t id = ui.Id("dockdrag");
        bool hot = (ui.Hot(grip, id) || ui.Hot(drag_zone, id)) && !maximized;
        if (hot && ui.in.pressed && ui.active == 0) { ui.active = kDockId; dock_area_ = a.id; dock_started_ = false; dock_x0_ = ui.in.mouse_x; dock_y0_ = ui.in.mouse_y; }
        if (hot && ui.active == 0) sh.cursor = 4;
    }
    // title hint for the free space
    if (drag_zone.w > 140) ui.TextIn(drag_zone, a.type == Editor::Viewport ? "" : "", P.text_faint, kSmall, 0);
    ui.PopId();

    // body
    Rect body{rc.x + 1, rc.y + kHeader, rc.w - 2, rc.h - kHeader - 1};
    ui.PushClip(body);
    ui.PushId(static_cast<uint32_t>(a.id * 7919 + 13));
    EditorCtx ctx{ui, *mission, a, a.st, body, sh};
    switch (a.type) {
        case Editor::Viewport: DrawViewport(ctx); break;
        case Editor::Graph: DrawGraph(ctx); break;
        case Editor::Attitude: DrawAttitude(ctx); break;
        case Editor::GroundTrack: DrawGroundTrack(ctx); break;
        case Editor::Console: DrawConsole(ctx); break;
        case Editor::Faults: DrawFaults(ctx); break;
        case Editor::Command: DrawCommand(ctx); break;
        case Editor::Planner: DrawPlanner(ctx); break;
        case Editor::Properties: DrawProperties(ctx); break;
        case Editor::Injection: DrawInjection(ctx); break;
        case Editor::Link: DrawLink(ctx); break;
        case Editor::Validation: DrawValidation(ctx); break;
        case Editor::Timeline: DrawTimeline(ctx); break;
        case Editor::Diagnostics: DrawDiagnostics(ctx); break;
        default: break;
    }
    ui.PopId();
    ui.PopClip();

    // structural actions are deferred to the end of the frame: they modify the tree we are iterating
    if (do_max) w.maximized = maximized ? -1 : a.id;
    if (!maximized && pending_op_ == Op::None) {
        if (do_sv) { pending_op_ = Op::SplitV; pending_area_ = a.id; }
        else if (do_sh) { pending_op_ = Op::SplitH; pending_area_ = a.id; }
        else if (do_close) { pending_op_ = Op::Close; pending_area_ = a.id; }
    }
}

void Studio::ApplyPending(Workspace& w) {
    if (pending_op_ == Op::None) return;
    Node* leaf = w.FindLeaf(pending_area_);
    if (leaf) {
        drag_div_ = nullptr;
        if (pending_op_ == Op::SplitV) w.SplitArea(leaf, true);
        else if (pending_op_ == Op::SplitH) w.SplitArea(leaf, false);
        else if (pending_op_ == Op::Close) w.Close(leaf);
    }
    pending_op_ = Op::None;
    pending_area_ = -1;
}

// Drag an area by its header to dock it somewhere else.
void Studio::HandleDock(Workspace& w, const Rect& region) {
    if (ui.active != kDockId || dock_area_ < 0) { if (ui.active != kDockId) dock_area_ = -1; return; }
    const UiInput& in = ui.in;
    Node* src = w.FindLeaf(dock_area_);
    if (!src) { ui.active = 0; dock_area_ = -1; return; }
    if (!dock_started_) {
        if (std::fabs(in.mouse_x - dock_x0_) + std::fabs(in.mouse_y - dock_y0_) > 8) dock_started_ = true;
        else { if (!in.mouse_down) { ui.active = 0; dock_area_ = -1; } return; }
    }
    sh.cursor = 4;
    // find target
    DropZone zone = DropZone::None;
    Node* target = nullptr;
    Rect zr;
    const float edge = 26;
    bool single = !src->parent;   // only one area: nothing to dock with
    if (!single && w.maximized < 0) {
        if (in.mouse_x < region.x + edge) { zone = DropZone::RootLeft; zr = {region.x, region.y, region.w * 0.25f, region.h}; }
        else if (in.mouse_x > region.r() - edge) { zone = DropZone::RootRight; zr = {region.r() - region.w * 0.25f, region.y, region.w * 0.25f, region.h}; }
        else if (in.mouse_y < region.y + edge) { zone = DropZone::RootTop; zr = {region.x, region.y, region.w, region.h * 0.25f}; }
        else if (in.mouse_y > region.b() - edge) { zone = DropZone::RootBottom; zr = {region.x, region.b() - region.h * 0.25f, region.w, region.h * 0.25f}; }
        if (zone == DropZone::None) {
            w.ForEachLeaf(w.root.get(), [&](Node* n) {
                if (n != src && n->rect.Contains(in.mouse_x, in.mouse_y)) target = n;
            });
            if (target) {
                const Rect& t = target->rect;
                float u = (in.mouse_x - t.x) / t.w, v = (in.mouse_y - t.y) / t.h;
                if (std::fabs(u - 0.5f) < 0.2f && std::fabs(v - 0.5f) < 0.2f) { zone = DropZone::Center; zr = t.Inset(t.w * 0.2f, t.h * 0.2f); }
                else {
                    float dl = u, dr = 1 - u, dt = v, db = 1 - v, m = std::min(std::min(dl, dr), std::min(dt, db));
                    if (m == dl) { zone = DropZone::Left; zr = {t.x, t.y, t.w * 0.5f, t.h}; }
                    else if (m == dr) { zone = DropZone::Right; zr = {t.x + t.w * 0.5f, t.y, t.w * 0.5f, t.h}; }
                    else if (m == dt) { zone = DropZone::Top; zr = {t.x, t.y, t.w, t.h * 0.5f}; }
                    else { zone = DropZone::Bottom; zr = {t.x, t.y + t.h * 0.5f, t.w, t.h * 0.5f}; }
                }
            }
        }
    }
    // overlays
    const theme::Palette& P = *ui.P;
    if (zone != DropZone::None) {
        ui.Fill(zr, A(P.accent, 0.28f), 6);
        ui.Stroke(zr, P.accent, 6, 2);
        const char* label = zone == DropZone::Center ? "Swap editors" : (zone >= DropZone::RootLeft ? "Dock to window edge" : "Dock here");
        ui.TextIn(zr, label, P.on_accent, kFont, 1, Face::Bold);
    }
    // ghost
    {
        std::string label = EditorName(src->area->type);
        float w2 = ui.TextW(label, kFont, Face::Bold) + 24;
        Rect g{in.mouse_x + 12, in.mouse_y + 8, w2, 26};
        ui.r->DrawShadow(g.x, g.y, g.w, g.h, 6, 14, 0, 4, A(P.shadow, 0.6f));
        ui.Fill(g, P.accent, 6);
        ui.TextIn(g, label, P.on_accent, kFont, 1, Face::Bold);
    }
    if (!in.mouse_down) {
        if (zone >= DropZone::RootLeft) w.DockRoot(src, zone);
        else if (zone != DropZone::None && target) w.Dock(src, target, zone);
        ui.active = 0; dock_area_ = -1; dock_started_ = false;
    }
}

// ------------------------------------------------------------------------------------ chrome
void Studio::TopBar(const Rect& bar) {
    const theme::Palette& P = *ui.P;
    sc::Mission& m = *mission;
    ui.Fill(bar, P.sidebar);
    ui.HLine(bar.x, bar.b() - 1, bar.w, P.border_soft);

    // ---- measure everything first, then decide what fits (nothing is ever drawn on top of anything else)
    const bool link_lost = m.hil && !m.link.Connected();
    std::string mode = link_lost ? "LINK LOST" : (m.gs.have_tm ? sc::ground::ModeName(m.gs.tm.mode) : "NO TELEMETRY");
    UiColor mode_col = link_lost ? P.danger : (m.gs.have_tm ? ModeColor(m.gs.tm.mode) : P.text_faint);
    int nf = 0;
    if (m.gs.have_tm) for (int i = 0; i < sc::kFaultCount; ++i) if (m.gs.tm.faults_active & (1u << i)) ++nf;
    std::string fault_s = nf ? std::to_string(nf) + (nf == 1 ? " fault" : " faults") : "nominal";
    std::string time_s = "T+ " + FormatDuration(m.time());
    const float gap = 6;
    const float w_mode = ui.TextW(mode, kFont, Face::Bold) + 28, w_fault = ui.TextW(fault_s, kFont, Face::Bold) + 22, w_time = ui.TextW("T+ 00:00:00", kFont, Face::Mono) + 12;
    const float w_theme = 52, w_speed = 70, w_reset = 52, w_run = 56;
    std::vector<float> tab_w;
    float tabs_total = 0;
    for (auto& w : ws) { float tw = ui.TextW(w->name, kFont) + 24; tab_w.push_back(tw); tabs_total += tw + 4; }
    tabs_total += 34;   // the "..." layout menu
    bool show_theme = true, show_fault = true, show_sub = true, collapse = false;
    auto right_w = [&] { return w_time + gap + w_run + gap + w_reset + gap + w_speed + gap + w_mode + gap + (show_fault ? w_fault + gap : 0.0f) + (show_theme ? w_theme + gap : 0.0f) + 14; };
    auto tabs_x = [&] { return show_sub ? 244.0f : 108.0f; };
    for (;;) {
        float need = collapse ? 214.0f : tabs_total;
        if (tabs_x() + need + 12 <= bar.w - right_w()) break;
        if (show_theme) show_theme = false;
        else if (show_fault && nf == 0) show_fault = false;     // an active-fault indicator is never hidden
        else if (show_sub) show_sub = false;
        else if (!collapse) collapse = true;
        else break;
    }

    // ---- brand
    ui.Text(14, 8, "PERIGEE", P.text_primary, type::kMd, Face::Bold);
    if (show_sub) ui.Text(98, 11.5f, "Spacecraft Engineering", P.text_muted, kSmall);

    // ---- workspaces
    float x = tabs_x();
    ui.PushId(0x7007);
    if (collapse) {
        std::vector<std::string> names;
        for (auto& w : ws) names.push_back(w->name);
        cur = ui.Dropdown({x, 5, 180, 26}, names, cur, "wsdd");
        x += 186;
    } else {
        for (size_t i = 0; i < ws.size(); ++i) {
            Rect tab{x, 5, tab_w[i], 26};
            if (ui.Button(tab, ws[i]->name, static_cast<int>(i) == cur ? 4 : 3, true, std::to_string(i).c_str())) cur = static_cast<int>(i);
            x += tab_w[i] + 4;
        }
    }
    {
        Rect b{x + 2, 5, 28, 26};
        uint32_t id = ui.Id("layoutmenu");
        int idx;
        if (ui.MenuResult(id, &idx)) {
            if (idx == 0) ws[cur]->maximized = -1;
            else if (idx == 1) ResetLayouts();
            else if (idx == 2) std::remove(path_.c_str());
            else if (idx == 3) theme.Toggle();
        }
        if (ui.Button(b, "...", 3, true, "lm")) {
            std::vector<MenuItem> items;
            items.push_back({"Restore maximised area", false, true, false});
            items.push_back({"Reset all workspaces to defaults", false, true, false});
            items.push_back({"Forget saved layout file", false, true, false});
            items.push_back({"Toggle dark / light theme", false, true, false});
            ui.OpenPopup(id, b, items);
        }
    }
    ui.PopId();

    // ---- transport and status (right to left)
    float rx = bar.r() - 12;
    if (show_theme) {
        rx -= w_theme; Rect b{rx, 5, w_theme, 26};
        if (ui.Button(b, theme.mode() == theme::Mode::Dark ? "Dark" : "Light", 0, true, "th")) theme.Toggle();
        rx -= gap;
    }
    {
        rx -= w_mode; Rect b{rx, 7, w_mode, 22};
        ui.Fill(b, A(mode_col, 0.18f), 11); ui.Stroke(b, A(mode_col, 0.7f), 11);
        ui.Led(b.x + 11, b.cy(), 3.2f, mode_col);
        ui.Text(b.x + 20, b.y + 4.5f, mode, mode_col, kFont, Face::Bold);
        rx -= gap;
    }
    if (show_fault) {
        rx -= w_fault; Rect b{rx, 7, w_fault, 22};
        UiColor c = nf ? P.danger : P.success;
        ui.Fill(b, A(c, 0.16f), 11);
        ui.Text(b.x + 11, b.y + 4.5f, fault_s, c, kFont, Face::Bold);
        rx -= gap;
    }
    {
        static const std::vector<std::string> sp = {"0.5x", "1x", "2x", "5x", "10x", "50x", "100x", "500x"};
        static const double val[] = {0.5, 1, 2, 5, 10, 50, 100, 500};
        int sel = 1;
        for (int i = 0; i < 8; ++i) if (std::fabs(val[i] - m.speed) < 1e-9) sel = i;
        rx -= w_speed; Rect b{rx, 6, w_speed, 24};
        ui.PushId(0x5eed);
        int ns = ui.Dropdown(b, sp, sel, "speed");
        ui.PopId();
        if (ns != sel) m.speed = val[ns];
        rx -= gap;
        ui.PushId(0x7a);
        rx -= w_reset; Rect rb{rx, 6, w_reset, 24};
        if (ui.Button(rb, "Reset", 0, true, "rs")) { m.Reset(); m.running = false; sh.trail.clear(); }
        rx -= gap;
        rx -= w_run; Rect pb{rx, 6, w_run, 24};
        if (ui.Button(pb, m.running ? "Pause" : "Run", m.running ? 0 : 1, true, "pp")) m.running = !m.running;
        ui.PopId();
        rx -= gap;
    }
    rx -= w_time;
    ui.Text(rx + 4, 10, time_s, P.text_primary, kFont, Face::Mono);
}

void Studio::StatusBar(const Rect& bar) {
    const theme::Palette& P = *ui.P;
    ui.Fill(bar, P.sidebar);
    ui.HLine(bar.x, bar.y, bar.w, P.border_soft);
    sc::Mission& m = *mission;
    std::string left = (m.hil ? "HIL  " : "SIL  ") + (m.link.transport() ? m.link.transport()->Name() : std::string("no link"));
    char b[160];
    std::snprintf(b, sizeof b, "   RTT %.1f ms   frames %llu/%llu   CRC errors %u", m.link.stats.rtt_ms, (unsigned long long)m.link.stats.rx_frames,
                  (unsigned long long)m.link.stats.tx_frames, m.link.stats.crc_errors);
    std::string right = FormatUtc(m.world.truth.jd) + " UTC    " + std::to_string(static_cast<int>(sh.fps)) + " fps";
    const std::string hints = "    Ctrl+Space maximise area   Space run/pause";
    float left_w = ui.TextW(left + b, kSmall);
    if (left_w + ui.TextW(right + hints, kSmall) + 40 < bar.w) right += hints;      // hints are dropped before anything can overlap
    if (left_w + ui.TextW(right, kSmall) + 24 > bar.w) right = std::to_string(static_cast<int>(sh.fps)) + " fps";
    ui.PushClip({bar.x, bar.y, std::max(0.0f, bar.w - ui.TextW(right, kSmall) - 20), bar.h});
    ui.Text(10, bar.y + 4.5f, left + b, P.text_muted, kSmall);
    ui.PopClip();
    ui.Text(bar.r() - 10 - ui.TextW(right, kSmall), bar.y + 4.5f, right, P.text_muted, kSmall);
}

}  // namespace nt::studio
