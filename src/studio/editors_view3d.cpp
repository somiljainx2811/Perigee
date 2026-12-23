// 3D viewport: software-projected scene drawn with the renderer's triangle / line primitives.
#include <algorithm>

#include "sim/orbit.h"
#include "studio/editor.h"

namespace nt::studio {
using namespace sc;

namespace {

struct Cam {
    Vec3d pos, fwd, right, up;
    double f = 600, cx = 0, cy = 0, near_z = 0.01;
    void Look(const Vec3d& p, const Vec3d& target, const Vec3d& up_hint) {
        pos = p;
        fwd = Normalized(target - p);
        right = Normalized(Cross(fwd, up_hint));
        up = Cross(right, fwd);
    }
    // returns false if behind the near plane
    bool Project(const Vec3d& w, float* sx, float* sy, double* depth = nullptr) const {
        Vec3d d = w - pos;
        double z = Dot(d, fwd);
        if (z < near_z) return false;
        *sx = static_cast<float>(cx + f * Dot(d, right) / z);
        *sy = static_cast<float>(cy - f * Dot(d, up) / z);
        if (depth) *depth = z;
        return true;
    }
    double Depth(const Vec3d& w) const { return Dot(w - pos, fwd); }
};

// is the point hidden behind the Earth sphere (centre at origin) as seen from the camera?
bool Occluded(const Cam& cam, const Vec3d& p) {
    Vec3d d = p - cam.pos;
    double L = Norm(d);
    d = d / L;
    double b = Dot(cam.pos, d), cc = Dot(cam.pos, cam.pos) - kRadiusEarth * kRadiusEarth;
    double disc = b * b - cc;
    if (disc < 0) return false;
    double t = -b - std::sqrt(disc);
    return t > 0 && t < L - 1.0;
}

struct Quad { Vec3d v[4]; UiColor col; Vec3d n; bool two_sided; bool grid; };

void BoxFaces(std::vector<Quad>& out, const Vec3d& c, const Vec3d& h, UiColor col, UiColor lens_col) {
    const double sx[8] = {-1, 1, 1, -1, -1, 1, 1, -1}, sy[8] = {-1, -1, 1, 1, -1, -1, 1, 1}, sz[8] = {-1, -1, -1, -1, 1, 1, 1, 1};
    Vec3d p[8];
    for (int i = 0; i < 8; ++i) p[i] = c + Vec3d(sx[i] * h.x, sy[i] * h.y, sz[i] * h.z);
    const int f[6][4] = {{0, 1, 2, 3}, {4, 7, 6, 5}, {0, 4, 5, 1}, {3, 2, 6, 7}, {0, 3, 7, 4}, {1, 5, 6, 2}};
    const Vec3d n[6] = {{0, 0, -1}, {0, 0, 1}, {0, -1, 0}, {0, 1, 0}, {-1, 0, 0}, {1, 0, 0}};
    for (int i = 0; i < 6; ++i) {
        Quad q;
        for (int k = 0; k < 4; ++k) q.v[k] = p[f[i][k]];
        q.col = (i == 1) ? lens_col : col;     // +Z face carries the payload lens
        q.n = n[i]; q.two_sided = false; q.grid = false;
        out.push_back(q);
    }
}

std::vector<Vec3d>& Stars() {
    static std::vector<Vec3d> s;
    if (s.empty()) { sim::Rng r(42); for (int i = 0; i < 520; ++i) s.push_back(Normalized(r.Gauss3())); }
    return s;
}

}  // namespace

void DrawViewport(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    Mission& m = c.m;
    const sim::Truth& tr = m.world.truth;
    if (st.d[0] == 0) { st.d[0] = 1.9; st.d[2] = 0.8; st.d[3] = 0.35; }
    if (st.d[1] == 0) { st.d[1] = 1; st.yaw = static_cast<float>(std::atan2(tr.sun_eci.y, tr.sun_eci.x) + 0.7); st.follow = false; }

    // ---- toolbar (wraps onto a second row in narrow areas)
    Flow fl({c.body.x + 6, c.body.y + 4, c.body.w - 12, 24});
    static const std::vector<std::string> modes = {"Orbit overview", "Spacecraft close-up"};
    st.view_mode = ui.Dropdown(fl.Next(c.body.w < 330 ? std::max(110.0f, c.body.w - 12) : 150), modes, st.view_mode, "vm");
    auto chip = [&](const char* label, bool* v) { ui.Toggle(fl.Next(ui.TextW(label) + 18), label, v, "chip"); };
    chip("Orbit", &st.show_orbit); chip("Trail", &st.show_trail); chip("Axes", &st.show_axes); chip("Vectors", &st.show_vectors); chip("Stations", &st.show_gs);
    if (st.view_mode == 0) chip("Follow", &st.follow);
    Rect view{c.body.x, fl.Bottom() + 4, c.body.w, c.body.b() - fl.Bottom() - 8};
    if (view.w < 50 || view.h < 50) return;
    const bool close = st.view_mode == 1;

    // ---- camera control
    uint32_t id = ui.Id("viewport3d");
    bool hot = ui.Hot(view, id);
    if (hot && ui.in.pressed) { ui.active = id; st.d[4] = ui.in.mouse_x; st.d[5] = ui.in.mouse_y; }
    if (ui.active == id && ui.in.mouse_down) {
        double dx = ui.in.mouse_x - st.d[4], dy = ui.in.mouse_y - st.d[5];
        st.d[4] = ui.in.mouse_x; st.d[5] = ui.in.mouse_y;
        if (close) { st.d[2] -= dx * 0.008; st.d[3] = std::clamp(st.d[3] + dy * 0.008, -1.5, 1.5); }
        else { st.yaw -= static_cast<float>(dx * 0.008); st.pitch = std::clamp(st.pitch + static_cast<float>(dy * 0.008), -1.5f, 1.5f); }
        c.sh.cursor = 4;
    }
    float wh = ui.TakeWheel(view);
    if (wh != 0) {
        if (close) st.d[0] = std::clamp(st.d[0] * std::exp(-wh * 0.12), 0.5, 60.0);
        else st.dist = std::clamp(st.dist * static_cast<float>(std::exp(-wh * 0.12)), 1.25f, 40.0f);
    }

    // ---- scene setup
    Cam cam;
    cam.cx = view.cx(); cam.cy = view.cy();
    cam.f = 0.5 * view.h / std::tan(19.0 * kDeg2Rad);
    Vec3d rh = Normalized(tr.r), vh = Normalized(tr.v);
    Vec3d cam_pos, target, up_hint(0, 0, 1);
    if (close) {
        Vec3d xl = Normalized(vh - rh * Dot(vh, rh)), yl = Cross(rh, xl);   // LVLH: x along track, up = zenith
        double dist = st.d[0], yaw = st.d[2], pit = st.d[3];
        Vec3d off = xl * (std::cos(pit) * std::cos(yaw)) + yl * (std::cos(pit) * std::sin(yaw)) + rh * std::sin(pit);
        target = tr.r; cam_pos = tr.r + off * dist; up_hint = rh;
        cam.near_z = 0.02;
    } else {
        double dist = st.dist * kRadiusEarth;
        double base = st.follow ? std::atan2(tr.r.y, tr.r.x) : 0.0;
        double yaw = base + st.yaw, pit = st.pitch;
        cam_pos = Vec3d(std::cos(pit) * std::cos(yaw), std::cos(pit) * std::sin(yaw), std::sin(pit)) * dist;
        target = Vec3d(); cam.near_z = dist * 0.02;
    }
    cam.Look(cam_pos, target, up_hint);

    ui.Fill(view, Rgb(0.012f, 0.015f, 0.03f), 5);
    ui.PushClip(view);
    UiRenderer& R = *ui.r;

    // stars
    for (const Vec3d& s : Stars()) {
        double z = Dot(s, cam.fwd);
        if (z <= 0.05) continue;
        float sx = static_cast<float>(cam.cx + cam.f * Dot(s, cam.right) / z), sy = static_cast<float>(cam.cy - cam.f * Dot(s, cam.up) / z);
        if (!view.Contains(sx, sy)) continue;
        float b = 0.25f + 0.55f * static_cast<float>(std::fabs(s.x * 7.3 + s.y * 3.1 + s.z * 11.9) - std::floor(std::fabs(s.x * 7.3 + s.y * 3.1 + s.z * 11.9)));
        R.DrawCircle(sx, sy, 0.5f + b * 0.9f, Rgb(0.85f, 0.9f, 1.0f, b));
    }
    // sun disc
    {
        Vec3d sd = tr.sun_eci;
        double z = Dot(sd, cam.fwd);
        if (z > 0.05) {
            float sx = static_cast<float>(cam.cx + cam.f * Dot(sd, cam.right) / z), sy = static_cast<float>(cam.cy - cam.f * Dot(sd, cam.up) / z);
            if (view.Inset(-40).Contains(sx, sy)) { R.DrawCircle(sx, sy, 22, Rgb(1.0f, 0.9f, 0.5f, 0.10f)); R.DrawCircle(sx, sy, 12, Rgb(1.0f, 0.92f, 0.55f, 0.25f)); R.DrawCircle(sx, sy, 6, Rgb(1.0f, 0.97f, 0.8f, 1.0f)); }
        }
    }

    // Earth
    {
        float ecx, ecy; double ed;
        double dcam = Norm(cam.pos);
        if (!close && cam.Project(Vec3d(), &ecx, &ecy, &ed) && dcam > kRadiusEarth * 1.01) {
            float rpx = static_cast<float>(cam.f * kRadiusEarth / std::sqrt(dcam * dcam - kRadiusEarth * kRadiusEarth));
            R.DrawCircle(ecx, ecy, rpx * 1.07f, Rgb(0.25f, 0.5f, 1.0f, 0.07f));
            R.DrawCircle(ecx, ecy, rpx * 1.035f, Rgb(0.3f, 0.55f, 1.0f, 0.13f));
            R.DrawCircle(ecx, ecy, rpx * 1.012f, Rgb(0.4f, 0.65f, 1.0f, 0.22f));
        }
        const int NLON = close ? 120 : 72, NLAT = close ? 60 : 36;
        std::vector<Vec3d> pos((NLON + 1) * (NLAT + 1));
        std::vector<UiRenderer::ImageVertex> vert((NLON + 1) * (NLAT + 1));
        std::vector<char> vis((NLON + 1) * (NLAT + 1));
        const double gm = tr.gmst;
        for (int j = 0; j <= NLAT; ++j) {
            double lat = (90.0 - 180.0 * j / NLAT) * kDeg2Rad;
            for (int i = 0; i <= NLON; ++i) {
                double lon = (-180.0 + 360.0 * i / NLON) * kDeg2Rad;
                Vec3d e(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat));
                Vec3d n = EcefToEci(e, gm);
                Vec3d p = n * kRadiusEarth;
                int k = j * (NLON + 1) + i;
                pos[k] = p;
                float sx, sy;
                bool ok = cam.Project(p, &sx, &sy);
                vis[k] = ok;
                double d = Dot(n, tr.sun_eci);
                float lit = static_cast<float>(std::clamp((d + 0.1) / 0.4, 0.0, 1.0));
                lit = lit * lit * (3 - 2 * lit);
                Vec3d to_cam = Normalized(cam.pos - p);
                float fres = static_cast<float>(std::clamp(1.0 - Dot(n, to_cam), 0.0, 1.0));
                float day = 0.28f + 0.8f * static_cast<float>(std::clamp(d, 0.0, 1.0));
                float rr = (0.035f + (day - 0.035f) * lit) + 0.10f * fres * fres * lit, gg = (0.045f + (day - 0.045f) * lit) + 0.22f * fres * fres * lit, bb = (0.10f + (day * 1.02f - 0.10f) * lit) + 0.45f * fres * fres * lit;
                vert[k] = {sx, sy, static_cast<float>(i) / NLON, static_cast<float>(j) / NLAT, Rgb(std::min(rr, 1.0f), std::min(gg, 1.0f), std::min(bb, 1.0f), 1.0f)};
            }
        }
        std::vector<UiRenderer::ImageVertex> tris;
        tris.reserve(NLON * NLAT * 6);
        for (int j = 0; j < NLAT; ++j)
            for (int i = 0; i < NLON; ++i) {
                int a = j * (NLON + 1) + i, b = a + 1, c2 = a + NLON + 1, d = c2 + 1;
                if (!(vis[a] && vis[b] && vis[c2] && vis[d])) continue;
                // front-facing test using the patch centre
                Vec3d mid = (pos[a] + pos[d]) * 0.5;
                if (Dot(mid, cam.pos - mid) <= 0) continue;
                tris.push_back(vert[a]); tris.push_back(vert[c2]); tris.push_back(vert[b]);
                tris.push_back(vert[b]); tris.push_back(vert[c2]); tris.push_back(vert[d]);
            }
        R.DrawImageTriangles(c.sh.earth_img, tris.data(), static_cast<int>(tris.size()));
    }

    auto line3 = [&](const Vec3d& a, const Vec3d& b, float w, UiColor col, bool test_occ = true) {
        // clip against the near plane
        double za = cam.Depth(a), zb = cam.Depth(b);
        Vec3d A3 = a, B3 = b;
        if (za < cam.near_z && zb < cam.near_z) return;
        if (za < cam.near_z) { double t = (cam.near_z - za) / (zb - za); A3 = a + (b - a) * t; }
        if (zb < cam.near_z) { double t = (cam.near_z - zb) / (za - zb); B3 = b + (a - b) * t; }
        if (test_occ && (Occluded(cam, A3) || Occluded(cam, B3))) return;
        float x0, y0, x1, y1;
        if (cam.Project(A3, &x0, &y0) && cam.Project(B3, &x1, &y1)) R.DrawLine(x0, y0, x1, y1, w, col);
    };

    // ground stations
    if (st.show_gs) {
        for (auto& s : kSites) {
            Vec3d p = EcefToEci(GeodeticToEcef(s.lat * kDeg2Rad, s.lon * kDeg2Rad, s.alt), tr.gmst);
            float sx, sy;
            if (!cam.Project(p, &sx, &sy) || Occluded(cam, p * 1.0001)) continue;
            if (Dot(p, cam.pos - p) <= 0) continue;
            sim::GroundSite gsite{s.name, s.lat, s.lon, s.alt, 5};
            bool vis_sc = sim::Look(gsite, tr.r, tr.gmst).el > 5 * kDeg2Rad;
            UiColor col = vis_sc ? P.success : Rgb(1, 1, 1, 0.85f);
            R.DrawCircle(sx, sy, 3.2f, col);
            if (!close) ui.Text(sx + 6, sy - 7, s.name, A(col, 0.9f), kSmall);
            if (vis_sc) line3(p, tr.r, 1.2f, A(P.success, 0.8f), false);
        }
    }
    // predicted orbit and trail
    if (st.show_orbit) {
        sim::Elements el0 = sim::StateToElements(tr.r, tr.v);
        double T = sim::Period(el0.a);
        const int N = 150;
        Vec3d prev; bool have = false;
        for (int i = 0; i <= N; ++i) {
            double t = T * i / N;
            sim::OrbitState s = sim::ElementsToState(sim::PropagateElements(el0, t));
            if (have) {
                bool ecl = InEclipse(s.r, tr.sun_eci);
                line3(prev, s.r, 1.4f, ecl ? Rgb(0.35f, 0.45f, 0.85f, 0.7f) : Rgb(0.6f, 0.9f, 1.0f, 0.85f));
            }
            prev = s.r; have = true;
        }
    }
    if (st.show_trail && c.sh.trail.size() > 1) {
        Vec3d prev = c.sh.trail.front().r; size_t n = c.sh.trail.size(), i = 0;
        for (auto& tp : c.sh.trail) { if (i++) line3(prev, tp.r, 1.5f, Rgb(1.0f, 0.82f, 0.3f, 0.25f + 0.6f * static_cast<float>(i) / n)); prev = tp.r; }
        line3(prev, tr.r, 1.5f, Rgb(1.0f, 0.82f, 0.3f, 0.9f));
    }

    // ---- spacecraft
    if (!Occluded(cam, tr.r)) {
        float sx, sy; double depth;
        if (cam.Project(tr.r, &sx, &sy, &depth)) {
            double s = close ? 1.0 : 30.0 * depth / (cam.f * 0.9);
            Quatd q = tr.q;
            auto W = [&](const Vec3d& pb) { return tr.r + Rotate(q, pb) * s; };
            std::vector<Quad> faces;
            UiColor body = Rgb(0.80f, 0.74f, 0.55f), lens = Rgb(0.95f, 0.5f, 0.2f);
            BoxFaces(faces, Vec3d(), Vec3d(0.10, 0.05, 0.17), body, lens);
            // solar wings along +/-Y (normal +X)
            for (int side = -1; side <= 1; side += 2) {
                Quad p;
                double y0 = side * 0.07, y1 = side * 0.45;
                p.v[0] = Vec3d(0.0, y0, -0.17); p.v[1] = Vec3d(0.0, y1, -0.17); p.v[2] = Vec3d(0.0, y1, 0.17); p.v[3] = Vec3d(0.0, y0, 0.17);
                p.col = Rgb(0.10f, 0.17f, 0.42f); p.n = Vec3d(1, 0, 0); p.two_sided = true; p.grid = true;
                faces.push_back(p);
            }
            Vec3d sun_b = RotateInv(q, tr.sun_eci);
            struct Item { double depth; const Quad* q; };
            std::vector<Item> items;
            for (auto& f : faces) { Vec3d ctr = (f.v[0] + f.v[2]) * 0.5; items.push_back({cam.Depth(W(ctr)), &f}); }
            std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.depth > b.depth; });
            Vec3d cam_b = RotateInv(q, (cam.pos - tr.r));
            for (auto& it : items) {
                const Quad& f = *it.q;
                Vec3d ctr = (f.v[0] + f.v[2]) * 0.5 * s;
                double facing = Dot(f.n, Normalized(cam_b - ctr));
                if (!f.two_sided && facing <= 0) continue;
                double nd = Dot(f.n, sun_b);
                if (f.two_sided) nd = std::fabs(nd);
                double lit = tr.eclipse ? 0.18 : 0.28 + 0.72 * std::max(0.0, nd);
                UiColor col = Rgb(static_cast<float>(f.col.r * lit), static_cast<float>(f.col.g * lit), static_cast<float>(f.col.b * lit));
                float px[4], py[4]; bool ok = true;
                for (int k = 0; k < 4; ++k) ok &= cam.Project(W(f.v[k]), &px[k], &py[k]);
                if (!ok) continue;
                R.DrawTriangle(px[0], py[0], px[1], py[1], px[2], py[2], col);
                R.DrawTriangle(px[0], py[0], px[2], py[2], px[3], py[3], col);
                UiColor edge = Rgb(0, 0, 0, 0.55f);
                for (int k = 0; k < 4; ++k) R.DrawLine(px[k], py[k], px[(k + 1) % 4], py[(k + 1) % 4], 1.0f, edge);
                if (f.grid) for (int g = 1; g < 4; ++g) {   // solar cell lines
                    float t = g / 4.0f;
                    R.DrawLine(px[0] + (px[3] - px[0]) * t, py[0] + (py[3] - py[0]) * t, px[1] + (px[2] - px[1]) * t, py[1] + (py[2] - py[1]) * t, 0.8f, Rgb(0.4f, 0.55f, 0.9f, 0.45f));
                }
            }
            // star tracker baffle on -Z
            { float bx, by; if (cam.Project(W(Vec3d(0, 0, -0.19)), &bx, &by)) R.DrawCircle(bx, by, std::max(1.5f, static_cast<float>(0.03 * s * cam.f / depth)), Rgb(0.05f, 0.05f, 0.08f)); }
            if (st.show_axes) {
                const Vec3d ax[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
                const UiColor col[3] = {Rgb(1.0f, 0.35f, 0.35f), Rgb(0.4f, 0.9f, 0.45f), Rgb(0.45f, 0.65f, 1.0f)};
                const char* lab[3] = {"X", "Y", "Z"};
                double L = (close ? 0.42 : 0.62) * s;
                if (c.m.gs.have_tm && (c.m.gs.tm.flags & kTfEkfInit)) {   // estimated attitude (thin) and reference (grey)
                    Quatd qe = c.m.gs.tm.q_est.as<double>(), qr = c.m.gs.tm.q_ref.as<double>();
                    for (int i = 0; i < 3; ++i) {
                        line3(tr.r, tr.r + Rotate(qe, ax[i]) * (L * 1.12), 1.0f, A(col[i], 0.55f), false);
                        if (c.m.gs.tm.mode >= kModeSun) line3(tr.r, tr.r + Rotate(qr, ax[i]) * (L * 1.25), 1.0f, Rgb(0.8f, 0.8f, 0.85f, 0.45f), false);
                    }
                }
                for (int i = 0; i < 3; ++i) {
                    Vec3d tip = tr.r + Rotate(q, ax[i]) * L;
                    line3(tr.r, tip, 2.2f, col[i], false);
                    float tx, ty; if (cam.Project(tip, &tx, &ty)) ui.Text(tx + 4, ty - 7, lab[i], col[i], kFont, Face::Bold);
                }
            }
            if (st.show_vectors) {
                double L = (close ? 0.55 : 0.95) * s;
                auto vec = [&](const Vec3d& dir, UiColor col, const char* name) {
                    Vec3d tip = tr.r + Normalized(dir) * L;
                    line3(tr.r, tip, 1.6f, col, false);
                    float tx, ty; if (cam.Project(tip, &tx, &ty)) { R.DrawCircle(tx, ty, 2.4f, col); if (close) ui.Text(tx + 5, ty - 6, name, col, kSmall); }
                };
                vec(tr.sun_eci, Rgb(1.0f, 0.9f, 0.3f), "sun");
                vec(-tr.r, Rgb(0.3f, 0.85f, 0.95f), "nadir");
                vec(tr.v, Rgb(1, 1, 1), "velocity");
                vec(tr.b_eci, Rgb(0.9f, 0.4f, 0.9f), "B");
                Vec3d h = Rotate(q, tr.wheel_w);
                if (Norm(h) > 1e-3) vec(h, Rgb(1.0f, 0.6f, 0.2f), "wheel h");
            }
            if (!close) ui.Text(sx + 16, sy - 20, "SC", Rgb(1.0f, 0.88f, 0.4f), kSmall, Face::Bold);
        }
    }
    ui.PopClip();
    // HUD
    {
        char b[160];
        std::snprintf(b, sizeof b, "alt %.0f km   |v| %.2f km/s   %s", (Norm(tr.r) - kRadiusEarth) / 1e3, Norm(tr.v) / 1e3, tr.eclipse ? "ECLIPSE" : "sunlit");
        const char* hint = "drag: orbit   wheel: zoom";
        float bw = ui.TextW(b, kSmall, Face::Mono), hw = ui.TextW(hint, kSmall);
        ui.Text(view.x + 10, view.b() - 20, ui.Fit(b, view.w - 20, kSmall), Rgb(1, 1, 1, 0.85f), kSmall, Face::Mono);
        if (bw + hw + 40 < view.w) ui.Text(view.r() - 10 - hw, view.b() - 20, hint, Rgb(1, 1, 1, 0.45f), kSmall);   // only when it cannot collide
        if (c.m.gs.have_tm && !close) {
            std::string md = ground::ModeName(c.m.gs.tm.mode);
            ui.Text(view.x + 10, view.y + 8, md, ModeColor(c.m.gs.tm.mode), kMd, Face::Bold);
        }
        if (close && st.show_vectors && view.h > 150) {
            const char* names[5] = {"sun", "nadir", "velocity", "magnetic field", "wheel momentum"};
            UiColor cols[5] = {Rgb(1.0f, 0.9f, 0.3f), Rgb(0.3f, 0.85f, 0.95f), Rgb(1, 1, 1), Rgb(0.9f, 0.4f, 0.9f), Rgb(1.0f, 0.6f, 0.2f)};
            for (int i = 0; i < 5; ++i) { ui.Fill({view.x + 12, view.y + 34 + i * 16.0f, 10, 3}, cols[i], 1); ui.Text(view.x + 28, view.y + 28 + i * 16.0f, names[i], Rgb(1, 1, 1, 0.8f), kSmall); }
        }
    }
}

}  // namespace nt::studio
