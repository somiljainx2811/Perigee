// Attitude & actuators, Properties, Fault Injection, Link/HIL, Validation, Diagnostics, Planner.
#include <cstring>
#include <fstream>
#include <unordered_map>

#include "sim/orbit.h"
#include "studio/editor.h"

namespace nt::studio {
using namespace sc;

namespace {
struct Form {
    Ui& ui; float x, w, y, y0;
    Form(EditorCtx& c, float pad = 10) : ui(c.ui), x(c.body.x + pad), w(c.body.w - 2 * pad - 6), y(c.body.y + 8 - c.st.scroll), y0(c.body.y + 8) {}
    Rect Row(float h = kRow) { Rect r{x, y, w, h}; y += h + 5; return r; }
    Rect Half(int i, float h = kRow) { float hw = (w - 6) / 2; return {x + i * (hw + 6), y, hw, h}; }
    Rect Third(int i, float h = kRow) { float tw = (w - 12) / 3; return {x + i * (tw + 6), y, tw, h}; }
    void Skip(float h = 5) { y += h; }
    void Label(const std::string& s) { y += ui.Para(x + 2, y + 1, w - 4, s, ui.P->text_muted, kSmall) + 3; }
    float ContentH() const { return y - y0 + 12; }
};
void BeginScroll(EditorCtx& c) { c.ui.Scroll(c.body, static_cast<float>(c.st.d[7]), &c.st.scroll); }
void EndScroll(EditorCtx& c, const Form& f) { c.st.d[7] = f.ContentH(); }
// drag a value that is stored in different units than displayed
bool DragU(Ui& ui, const Rect& r, const char* label, double* v, double scale, double lo, double hi, double per_px, const char* fmt, const char* unit) {
    double t = *v * scale;
    if (ui.Drag(r, label, &t, lo, hi, per_px, fmt, unit)) { *v = t / scale; return true; }
    return false;
}
void KeyVal(Ui& ui, Form& f, const char* k, const std::string& v, UiColor col) {
    std::string vs = ui.Fit(v, std::max(40.0f, f.w - 70), kSmall);                 // value keeps priority but never pushes the key out
    float vw = ui.TextW(vs, kSmall, Face::Mono);
    ui.Text(f.x + 4, f.y, ui.Fit(k, std::max(20.0f, f.w - vw - 20), kSmall), ui.P->text_muted, kSmall);
    ui.Text(f.x + f.w - 4 - vw, f.y, vs, col, kSmall, Face::Mono);
    f.y += 17;
}
std::string Fmt(const char* fmt, double a, double b = 0, double c = 0) { char buf[96]; std::snprintf(buf, sizeof buf, fmt, a, b, c); return buf; }
}  // namespace

// ------------------------------------------------------------------------------------ Attitude & actuators
void DrawAttitude(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P;
    BeginScroll(c);
    ui.PushClip(c.body);
    Form f(c);
    const TelemetryMsg& tm = c.m.gs.tm;
    bool have = c.m.gs.have_tm;
    if (!have) { ui.Text(f.x, f.y, "Waiting for telemetry... press Run.", P.text_muted); ui.PopClip(); return; }
    const double r2d = kRad2Deg;
    // pointing error headline
    {
        Rect r = f.Row(64);
        ui.Fill(r, P.surface_alt, 6);
        float e = tm.att_err_deg;
        UiColor col = e < 0.3f ? P.success : (e < 2.0f ? P.warning : P.danger);
        char b[32]; std::snprintf(b, sizeof b, "%.3f", e);
        ui.Text(r.x + 14, r.y + 8, b, col, type::kXl, Face::Bold);
        ui.Text(r.x + 14 + ui.TextW(b, type::kXl, Face::Bold) + 6, r.y + 24, "deg", P.text_muted, kFont);
        ui.Text(r.x + 14, r.y + 44, "pointing error vs reference", P.text_muted, kSmall);
        // gizmo: body axes projected on a circle
        float gx = r.r() - 36, gy = r.cy();
        ui.r->DrawCircle(gx, gy, 27, A(P.bg, 0.9f));
        Quatd q = c.m.world.truth.q;
        Vec3d ax[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        UiColor cols[3] = {Rgb(0.95f, 0.35f, 0.35f), Rgb(0.4f, 0.85f, 0.45f), Rgb(0.4f, 0.6f, 1.0f)};
        // view from the orbit frame: use the body axes expressed in the (nadir-aligned) reference; simple ECI projection with fixed tilt
        struct A3 { double d; int i; Vec3d v; } order[3];
        for (int i = 0; i < 3; ++i) { Vec3d v = Rotate(q, ax[i]); order[i] = {v.y * 0.35 + v.x * 0.0 - v.z * 0.0, i, v}; }
        std::sort(order, order + 3, [](const A3& a, const A3& b) { return a.d < b.d; });
        for (auto& o : order) {
            float px = gx + static_cast<float>(o.v.x * 23 - o.v.y * 6), py = gy - static_cast<float>(o.v.z * 23 + o.v.y * 6);
            ui.r->DrawLine(gx, gy, px, py, 2.0f, cols[o.i]);
            ui.r->DrawCircle(px, py, 2.6f, cols[o.i]);
        }
    }
    f.y += 0;
    if (ui.Section(f.x, f.y, f.w, "Attitude estimate", &c.st.open[0])) {
        f.y += 30;
        Vec3d eul = ToEulerZYX(tm.q_est.as<double>()) * r2d;
        KeyVal(ui, f, "quaternion (w x y z)", Fmt("%.4f %.4f", tm.q_est.w, tm.q_est.x) + Fmt(" %.4f %.4f", tm.q_est.y, tm.q_est.z), P.text_primary);
        KeyVal(ui, f, "roll / pitch / yaw [deg]", Fmt("%.2f  %.2f  %.2f", eul.x, eul.y, eul.z), P.text_primary);
        if (tm.flags & kTfEkfInit) {
            double est_err = AngleBetween(tm.q_est.as<double>(), c.m.world.truth.q) * r2d;
            KeyVal(ui, f, "estimation error vs truth [deg]", Fmt("%.4f", est_err), est_err < 0.1 ? P.success : P.warning);
        }
        KeyVal(ui, f, "EKF 1-sigma attitude [deg]", Fmt("%.3f  %.3f  %.3f", tm.sigma_deg.x, tm.sigma_deg.y, tm.sigma_deg.z), P.text_primary);
        KeyVal(ui, f, "gyro bias estimate [deg/s]", Fmt("%.4f  %.4f  %.4f", tm.bias.x * r2d, tm.bias.y * r2d, tm.bias.z * r2d), P.text_primary);
        std::string used = std::string((tm.flags & kTfUsedSt) ? "STAR " : "") + ((tm.flags & kTfUsedSun) ? "SUN " : "") + ((tm.flags & kTfUsedMag) ? "MAG " : "");
        KeyVal(ui, f, "measurements fused (last step)", used.empty() ? "gyro only" : used, P.accent_text);
        f.Skip(4);
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Body rates [deg/s]", &c.st.open[1])) {
        f.y += 30;
        const char* ax = "XYZ";
        for (int i = 0; i < 3; ++i) {
            double est = tm.w_est[i] * r2d, tru = c.m.world.truth.w[i] * r2d;
            ui.Text(f.x + 4, f.y + 3, std::string(1, ax[i]), P.text_muted, kFont, Face::Bold);
            float nw_ = std::min(170.0f, std::max(60.0f, f.w * 0.5f));
            Rect b{f.x + 22, f.y + 4, std::max(24.0f, f.w - 22 - nw_ - 10), 12};
            ui.BiBar(b, static_cast<float>(est / 2.0), Rgb(0.4f, 0.6f, 1.0f));
            ui.Text(b.r() + 8, f.y + 2, ui.Fit(Fmt("%+.4f", est) + Fmt(" (%+.4f)", tru), nw_, kSmall), P.text_primary, kSmall, Face::Mono);
            f.y += 19;
        }
        ui.Text(f.x + 4, f.y, "estimated (truth in brackets)", P.text_faint, kSmall); f.y += 22;
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Reaction wheels", &c.st.open[2])) {
        f.y += 30;
        const char* ax = "XYZ";
        const double wmax = c.m.world.sc.wheel.w_max;
        for (int i = 0; i < 3; ++i) {
            double w = tm.wheel_w[i];
            double frac = w / wmax;
            UiColor col = std::fabs(frac) > 0.85 ? P.danger : (std::fabs(frac) > 0.65 ? P.warning : Rgb(0.95f, 0.6f, 0.3f));
            ui.Text(f.x + 4, f.y + 3, std::string(1, ax[i]), P.text_muted, kFont, Face::Bold);
            float nw_ = std::min(170.0f, std::max(60.0f, f.w * 0.5f));
            Rect b{f.x + 22, f.y + 4, std::max(24.0f, f.w - 22 - nw_ - 10), 12};
            ui.BiBar(b, static_cast<float>(frac), col);
            ui.Text(b.r() + 8, f.y + 2, ui.Fit(Fmt("%+6.0f rpm", w * 60.0 / (2 * kPiT<double>)) + Fmt("  %+.2f mNm", tm.wheel_tq[i] * 1e3), nw_, kSmall), P.text_primary, kSmall, Face::Mono);
            f.y += 19;
        }
        double h = Norm(tm.wheel_w) * c.m.world.sc.wheel.inertia * 1e3;
        KeyVal(ui, f, "wheel momentum |h| [mN m s]", Fmt("%.2f  (capacity %.1f/axis)", h, c.m.world.sc.wheel.inertia * wmax * 1e3), P.text_primary);
        f.Skip(4);
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Magnetorquers [A m2]", &c.st.open[3])) {
        f.y += 30;
        const char* ax = "XYZ";
        for (int i = 0; i < 3; ++i) {
            ui.Text(f.x + 4, f.y + 3, std::string(1, ax[i]), P.text_muted, kFont, Face::Bold);
            float nw_ = std::min(170.0f, std::max(60.0f, f.w * 0.5f));
            Rect b{f.x + 22, f.y + 4, std::max(24.0f, f.w - 22 - nw_ - 10), 12};
            ui.BiBar(b, static_cast<float>(tm.mtq[i] / c.m.world.sc.mtq_max), Rgb(0.75f, 0.5f, 0.95f));
            ui.Text(b.r() + 8, f.y + 2, ui.Fit(Fmt("%+.3f", tm.mtq[i]), nw_, kSmall), P.text_primary, kSmall, Face::Mono);
            f.y += 19;
        }
        f.Skip(4);
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Reference and flags", &c.st.open[4])) {
        f.y += 30;
        KeyVal(ui, f, "mode", ground::ModeName(tm.mode), ModeColor(tm.mode));
        KeyVal(ui, f, "controller", tm.ctrl == kCtrlLqr ? "LQR" : "PID", P.text_primary);
        KeyVal(ui, f, "slewing", (tm.flags & kTfSlewing) ? "yes" : "no", (tm.flags & kTfSlewing) ? P.warning : P.text_muted);
        KeyVal(ui, f, "momentum dump", (tm.flags & kTfMomDump) ? "active" : "idle", (tm.flags & kTfMomDump) ? P.warning : P.text_muted);
        KeyVal(ui, f, "in eclipse (onboard prediction)", (tm.flags & kTfEclipse) ? "yes" : "no", P.text_primary);
        KeyVal(ui, f, "innovation st / sun / mag [deg]", Fmt("%.3f  %.3f  %.3f", tm.innov_st_deg, tm.innov_sun_deg, tm.innov_mag_deg), P.text_primary);
    } else f.y += 30;
    EndScroll(c, f);
    ui.PopClip();
}

// ------------------------------------------------------------------------------------ Properties
void DrawProperties(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    BeginScroll(c);
    ui.PushClip(c.body);
    Form f(c);
    Mission& m = c.m;
    sim::World& w = m.world;
    {
        // text first (wrapped), button on its own row underneath: nothing can run underneath the button
        float th = ui.Para(f.x + 10, f.y + 6, f.w - 20, "Edits apply when the mission is restarted.", P.text_primary, kSmall);
        Rect r{f.x, f.y, f.w, th + 48};
        ui.Fill(r, A(P.accent, 0.12f), 6);
        ui.Para(f.x + 10, f.y + 6, f.w - 20, "Edits apply when the mission is restarted.", P.text_primary, kSmall);
        if (ui.Button({r.x + 8, r.y + th + 14, std::min(150.0f, r.w - 16), 26}, "Apply & restart", 1, true, "ap")) { m.Reset(); m.running = true; c.sh.trail.clear(); }
        f.y += r.h + 5;
    }
    double seed = static_cast<double>(m.seed);
    if (ui.Drag(f.Row(), "Random seed", &seed, 1, 99999, 0.2, "%.0f")) m.seed = static_cast<uint64_t>(seed);

    if (ui.Section(f.x, f.y, f.w, "Orbit", &st.open[0])) {
        f.y += 30;
        sim::Elements& e = w.ic.orbit;
        double alt = (e.a - kRadiusEarth) / 1e3;
        if (ui.Drag(f.Half(0), "Altitude", &alt, 300, 1500, 0.5, "%.0f", "km")) e.a = kRadiusEarth + alt * 1e3;
        ui.Drag(f.Half(1), "Eccentricity", &e.e, 0, 0.1, 0.0002, "%.4f");
        f.y += kRow + 5;
        DragU(ui, f.Half(0), "Inclination", &e.i, kRad2Deg, 0, 180, 0.2, "%.2f", "deg");
        DragU(ui, f.Half(1), "RAAN", &e.raan, kRad2Deg, 0, 360, 0.5, "%.1f", "deg");
        f.y += kRow + 5;
        DragU(ui, f.Half(0), "Arg. perigee", &e.argp, kRad2Deg, 0, 360, 0.5, "%.1f", "deg");
        DragU(ui, f.Half(1), "True anomaly", &e.nu, kRad2Deg, 0, 360, 0.5, "%.1f", "deg");
        f.y += kRow + 5;
        double epoch_day = w.ic.jd0 - JulianDate(2026, 1, 1, 0);
        if (ui.Drag(f.Row(), "Epoch (days after 2026-01-01)", &epoch_day, 0, 730, 0.3, "%.1f", "d")) w.ic.jd0 = JulianDate(2026, 1, 1, 0) + epoch_day;
        ui.Text(f.x + 4, f.y - 2, "UTC " + FormatUtc(w.ic.jd0) + "     period " + Fmt("%.1f", sim::Period(e.a) / 60.0) + " min", P.text_faint, kSmall); f.y += 20;
        ui.Check(f.x, f.y, "J2 gravity", &w.j2, nullptr); { bool dummy = w.drag; float cw; ui.Check(f.x + 120, f.y, "Atmospheric drag", &w.drag, &cw); (void)dummy; }
        f.y += 26;
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Initial conditions", &st.open[1])) {
        f.y += 30;
        f.Label("Body rates");
        DragU(ui, f.Third(0), "wx", &w.ic.w0.x, kRad2Deg, -20, 20, 0.05, "%.2f", "d/s");
        DragU(ui, f.Third(1), "wy", &w.ic.w0.y, kRad2Deg, -20, 20, 0.05, "%.2f", "d/s");
        DragU(ui, f.Third(2), "wz", &w.ic.w0.z, kRad2Deg, -20, 20, 0.05, "%.2f", "d/s");
        f.y += kRow + 5;
        f.Label("Initial wheel speed");
        DragU(ui, f.Third(0), "X", &w.ic.wheel0.x, 60.0 / (2 * kPiT<double>), -6000, 6000, 10, "%.0f", "rpm");
        DragU(ui, f.Third(1), "Y", &w.ic.wheel0.y, 60.0 / (2 * kPiT<double>), -6000, 6000, 10, "%.0f", "rpm");
        DragU(ui, f.Third(2), "Z", &w.ic.wheel0.z, 60.0 / (2 * kPiT<double>), -6000, 6000, 10, "%.0f", "rpm");
        f.y += kRow + 5;
        if (ui.Button(f.Half(0), "Stable start (no tumble)", 0, true, "ns")) w.ic.w0 = Vec3d();
        if (ui.Button(f.Half(1), "Random tumble 5 deg/s", 0, true, "rt")) { sim::Rng r(m.seed + static_cast<uint64_t>(m.time() * 100) + 3); w.ic.w0 = Normalized(r.Gauss3()) * (5.0 * kDeg2Rad); w.ic.q0 = Normalized(Quatd(r.Gauss(), r.Gauss(), r.Gauss(), r.Gauss())); }
        f.y += kRow + 9;
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Spacecraft (truth model)", &st.open[2])) {
        f.y += 30;
        sim::SpacecraftParams& s = w.sc;
        ui.Drag(f.Half(0), "Mass", &s.mass, 1, 100, 0.05, "%.1f", "kg");
        ui.Drag(f.Half(1), "MTQ limit", &s.mtq_max, 0.02, 2, 0.002, "%.2f", "A m2");
        f.y += kRow + 5;
        ui.Drag(f.Third(0), "Ixx", &s.J.m[0][0], 0.02, 2, 0.001, "%.3f");
        ui.Drag(f.Third(1), "Iyy", &s.J.m[1][1], 0.02, 2, 0.001, "%.3f");
        ui.Drag(f.Third(2), "Izz", &s.J.m[2][2], 0.02, 2, 0.001, "%.3f");
        f.y += kRow + 5;
        ui.Drag(f.Third(0), "Ixy", &s.J.m[0][1], -0.05, 0.05, 0.0002, "%.4f");
        ui.Drag(f.Third(1), "Ixz", &s.J.m[0][2], -0.05, 0.05, 0.0002, "%.4f");
        ui.Drag(f.Third(2), "Iyz", &s.J.m[1][2], -0.05, 0.05, 0.0002, "%.4f");
        s.J.m[1][0] = s.J.m[0][1]; s.J.m[2][0] = s.J.m[0][2]; s.J.m[2][1] = s.J.m[1][2];
        f.y += kRow + 5;
        DragU(ui, f.Half(0), "Wheel Iw", &s.wheel.inertia, 1e6, 5, 500, 0.5, "%.0f", "e-6");
        DragU(ui, f.Half(1), "Wheel max torque", &s.wheel.tq_max, 1e3, 0.2, 30, 0.02, "%.1f", "mNm");
        f.y += kRow + 5;
        DragU(ui, f.Half(0), "Wheel max speed", &s.wheel.w_max, 60.0 / (2 * kPiT<double>), 1000, 12000, 20, "%.0f", "rpm");
        DragU(ui, f.Half(1), "Wheel Coulomb friction", &s.wheel.coulomb, 1e6, 0, 200, 0.3, "%.0f", "uNm");
        f.y += kRow + 5;
        f.Label("Residual magnetic dipole (disturbance)");
        ui.Drag(f.Third(0), "x", &s.residual_dipole.x, -0.2, 0.2, 0.0005, "%.3f");
        ui.Drag(f.Third(1), "y", &s.residual_dipole.y, -0.2, 0.2, 0.0005, "%.3f");
        ui.Drag(f.Third(2), "z", &s.residual_dipole.z, -0.2, 0.2, 0.0005, "%.3f");
        f.y += kRow + 5;
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Virtual sensors", &st.open[3])) {
        f.y += 30;
        sim::SensorParams& s = w.sens;
        DragU(ui, f.Half(0), "Gyro noise", &s.gyro_noise, 1e4, 0.1, 50, 0.05, "%.2f", "e-4");
        DragU(ui, f.Half(1), "Gyro bias drift", &s.gyro_rrw, 1e6, 0, 40, 0.05, "%.1f", "e-6");
        f.y += kRow + 5;
        DragU(ui, f.Half(0), "Gyro initial bias", &s.gyro_bias0, kRad2Deg, 0, 1, 0.002, "%.3f", "d/s");
        DragU(ui, f.Half(1), "Star tracker noise", &s.st_sigma, 206265.0, 1, 600, 0.5, "%.0f", "arcsec");
        f.y += kRow + 5;
        DragU(ui, f.Half(0), "Sun sensor noise", &s.sun_sigma, kRad2Deg, 0.01, 5, 0.01, "%.2f", "deg");
        ui.Drag(f.Half(1), "Magnetometer noise", &s.mag_sigma, 0.01, 5, 0.01, "%.2f", "uT");
        f.y += kRow + 5;
        ui.Drag(f.Half(0), "GPS position noise", &s.gps_pos_sigma, 0.1, 50, 0.1, "%.1f", "m");
        DragU(ui, f.Half(1), "Star tracker sun keep-out", &s.st_sun_keepout, kRad2Deg, 5, 90, 0.2, "%.0f", "deg");
        f.y += kRow + 5;
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Flight software model", &st.open[4])) {
        f.y += 30;
        FswParams& p = m.fsw;
        auto fl = [&](const Rect& r, const char* label, float* v, double lo, double hi, double step, const char* fmt, const char* unit, double scale = 1) {
            double t = *v * scale;
            if (ui.Drag(r, label, &t, lo, hi, step, fmt, unit)) *v = static_cast<float>(t / scale);
        };
        fl(f.Third(0), "J model xx", &p.J.m[0][0], 0.02, 2, 0.001, "%.3f", "");
        fl(f.Third(1), "J model yy", &p.J.m[1][1], 0.02, 2, 0.001, "%.3f", "");
        fl(f.Third(2), "J model zz", &p.J.m[2][2], 0.02, 2, 0.001, "%.3f", "");
        f.y += kRow + 5;
        fl(f.Half(0), "EKF gyro noise (ARW)", &p.ekf.gyro_arw, 0.1, 50, 0.05, "%.2f", "e-4", 1e4);
        fl(f.Half(1), "EKF bias drift (RRW)", &p.ekf.gyro_rrw, 0.1, 100, 0.1, "%.1f", "e-6", 1e6);
        f.y += kRow + 5;
        fl(f.Half(0), "EKF star tracker sigma", &p.ekf.st_sigma, 10, 1000, 0.5, "%.0f", "arcsec", 206265.0);
        fl(f.Half(1), "EKF sun sigma", &p.ekf.sun_sigma, 0.05, 5, 0.01, "%.2f", "deg", kRad2Deg);
        f.y += kRow + 5;
        fl(f.Half(0), "EKF magnetometer sigma", &p.ekf.mag_sigma, 0.5, 20, 0.05, "%.1f", "deg", kRad2Deg);
        fl(f.Half(1), "B-dot gain", &p.bdot_gain, 1, 200, 0.2, "%.0f", "");
        f.y += kRow + 5;
        f.y += ui.Para(f.x + 2, f.y, f.w - 4, "Flight-software model error vs truth is intentional: it tests robustness.", P.text_faint, kSmall) + 4;
    } else f.y += 30;
    EndScroll(c, f);
    ui.PopClip();
}

// ------------------------------------------------------------------------------------ Fault injection
void DrawInjection(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P;
    BeginScroll(c);
    ui.PushClip(c.body);
    Form f(c);
    Mission& m = c.m;
    f.y += ui.Para(f.x + 2, f.y, f.w - 4, "Inject failures into the simulated hardware. The flight software must detect and handle them.", P.text_muted, kSmall) + 6;
    int any = 0; for (int i = 0; i < sim::kFkCount; ++i) any += m.fault_on[i];
    if (any && ui.Button({f.x + f.w - 130, f.y - 2, 130, 22}, "Remove all faults", 0, true, "rmall")) for (int i = 0; i < sim::kFkCount; ++i) if (m.fault_on[i]) m.InjectFault(i, false);
    f.y += 4;
    const char* group[] = {"Sensors", "Sensors", "Sensors", "Sensors", "Sensors", "Sensors", "Sensors", "Sensors", "Sensors", "Sensors", "Sensors", "Actuators", "Actuators", "Actuators", "Actuators", "Actuators", "Actuators", "Environment"};
    const char* last = "";
    for (int i = 0; i < sim::kFkCount; ++i) {
        const sim::FaultInfo& fi = sim::FaultCatalog(i);
        if (std::strcmp(last, group[i]) != 0) { last = group[i]; ui.Text(f.x + 2, f.y + 4, last, P.accent_text, kFont, Face::Bold); f.y += 24; }
        Rect r{f.x, f.y, f.w, 26}; f.y += 29;
        bool on = m.fault_on[i];
        ui.Fill(r, on ? A(P.danger, 0.10f) : A(P.surface_alt, 0.5f), 5);
        ui.Led(r.x + 13, r.cy(), 3.6f, on ? P.danger : P.text_faint, on);
        bool has_mag = fi.unit[0] != 0;
        float magw = has_mag ? 90.0f : 0.0f;
        ui.Text(r.x + 28, r.y + 6, ui.Fit(fi.name, r.w - 28 - 84 - magw - 8), on ? P.text_primary : P.text_muted);
        Rect bt{r.r() - 76, r.y + 2, 72, 22};
        if (ui.Button(bt, on ? "Remove" : "Inject", on ? 0 : 2, true, fi.key)) m.InjectFault(i, !on);
        if (has_mag) ui.Drag({bt.x - magw - 6, r.y + 2, magw, 22}, "", &m.fault_mag[i], fi.lo, fi.hi, (fi.hi - fi.lo) / 400.0, fi.hi > 100 ? "%.0f" : "%.2f", fi.unit);
    }
    f.Skip(6);
    ui.Text(f.x + 2, f.y + 4, "Events", P.accent_text, kFont, Face::Bold); f.y += 24;
    {
        Rect r = f.Row(28);
        static double imp = 10;
        ui.Drag({r.x, r.y, r.w - 138, 26}, "Angular impulse", &imp, 1, 100, 0.2, "%.0f", "mNms");
        if (ui.Button({r.r() - 132, r.y + 1, 132, 24}, "Hit spacecraft", 2, true, "imp")) m.Impulse(imp);
    }
    {
        Rect r = f.Row(28);
        static double bo = 10;
        ui.Drag({r.x, r.y, r.w - 138, 26}, "Link blackout", &bo, 1, 120, 0.2, "%.0f", "s");
        if (ui.Button({r.r() - 132, r.y + 1, 132, 24}, "Cut the link", 2, true, "blk")) m.Blackout(bo);
    }
    EndScroll(c, f);
    ui.PopClip();
}

// ------------------------------------------------------------------------------------ Link / HIL
void DrawLink(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    BeginScroll(c);
    ui.PushClip(c.body);
    Form f(c);
    Mission& m = c.m;
    static std::vector<std::string> ports;
    static bool scanned = false;
    if (!scanned) { ports = link::SerialPort::ListPorts(); scanned = true; }
    // status banner
    {
        Rect r = f.Row(44);
        bool ok = m.link.Connected();
        UiColor col = ok ? (m.hil ? P.warning : P.success) : P.danger;
        ui.Fill(r, A(col, 0.12f), 6);
        ui.Led(r.x + 16, r.cy(), 5, col);
        ui.Text(r.x + 34, r.y + 6, m.hil ? "Hardware-in-the-loop" : "Software-in-the-loop", P.text_primary, kMd, Face::Bold);
        ui.Text(r.x + 34, r.y + 26, m.link.transport() ? m.link.transport()->Name() : "disconnected", P.text_muted, kSmall);
    }
    if (ui.Section(f.x, f.y, f.w, "Flight computer", &st.open[0])) {
        f.y += 30;
        if (ui.Button(f.Half(0), "Software (in-process)", m.hil ? 0 : 4, true, "sil")) { bool run = m.running; m.Reset(); m.running = run; c.sh.trail.clear(); }
        Rect hb = f.Half(1);
        ui.Text(hb.x + 4, hb.y + 5, m.hil ? "ESP32 connected" : "or connect an ESP32:", P.text_muted, kSmall);
        f.y += kRow + 6;
        ui.Text(f.x + 2, f.y, "Serial port", P.text_muted, kSmall); f.y += 16;
        std::vector<std::string> pl = ports.empty() ? std::vector<std::string>{"(no serial ports found)"} : ports;
        int sel = std::clamp(st.sel, 0, static_cast<int>(pl.size()) - 1);
        Rect pr = f.Row();
        float rescan_w = std::min(70.0f, pr.w * 0.3f);
        sel = ui.Dropdown({pr.x, pr.y, std::max(40.0f, pr.w - rescan_w - 4), pr.h}, pl, sel, "port");
        st.sel = sel;
        if (ui.Button({pr.r() - rescan_w, pr.y, rescan_w, pr.h}, "Rescan", 0, true, "scan")) ports = link::SerialPort::ListPorts();
        static const std::vector<std::string> bauds = {"115200", "460800", "921600", "1000000", "2000000"};
        static const int bv[] = {115200, 460800, 921600, 1000000, 2000000};
        int bi = std::clamp(static_cast<int>(st.d[0]) == 0 ? 2 : static_cast<int>(st.d[0]) - 1, 0, 4);
        Flow bf({f.x, f.y, f.w, kRow});
        Rect bl = bf.Next(ui.TextW("Baud", kSmall) + 6); ui.Text(bl.x + 2, bl.y + 6, "Baud", P.text_muted, kSmall);
        bi = ui.Dropdown(bf.Next(110), bauds, bi, "baud");
        st.d[0] = bi + 1;
        bool have_port = !ports.empty();
        Rect cb = bf.Next(120);
        f.y = bf.Bottom() + 6;
        if (m.hil) { if (ui.Button(cb, "Disconnect", 2, true, "dc")) { m.Reset(); c.sh.trail.clear(); } }
        else if (ui.Button(cb, "Connect HIL", 1, have_port, "cn")) {
            bool run = m.running; m.Reset();
            if (m.ConnectHil(ports[sel], bv[bi])) { m.running = run; c.sh.trail.clear(); }
        }
        if (!m.link_error.empty()) f.y += ui.Para(f.x + 2, f.y, f.w - 4, m.link_error, P.danger, kSmall) + 4;
        f.y += ui.Para(f.x + 2, f.y, f.w - 4, "In HIL the simulator stays here; only sensor/actuator frames cross the cable.", P.text_faint, kSmall) + 4;
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Link statistics", &st.open[1])) {
        f.y += 30;
        const auto& s = m.link.stats;
        auto kv = [&](const char* k, const std::string& v) { KeyVal(ui, f, k, v, P.text_primary); };
        kv("frames sent / received", Fmt("%.0f / %.0f", static_cast<double>(s.tx_frames), static_cast<double>(s.rx_frames)));
        kv("bytes sent / received", Fmt("%.0f / %.0f", static_cast<double>(s.tx_bytes), static_cast<double>(s.rx_bytes)));
        kv("round-trip (sensor -> actuator)", Fmt("%.1f ms (max %.1f)", s.rtt_ms, s.rtt_max_ms));
        kv("CRC / framing errors at ground", Fmt("%.0f", static_cast<double>(s.crc_errors)));
        kv("frames dropped / corrupted (injected)", Fmt("%.0f / %.0f", static_cast<double>(s.dropped), static_cast<double>(s.corrupted)));
        const TelemetryMsg& tm = m.gs.tm;
        kv("CRC errors seen by flight computer", Fmt("%.0f", static_cast<double>(tm.rx_crc_err)));
        kv("sensor stream timeouts", Fmt("%.0f", static_cast<double>(tm.sens_missed)));
        kv("actuator watchdog", m.watchdog_tripped ? "TRIPPED (speed hold)" : "ok");
        if (m.hil) kv("flow-control stalls", Fmt("%.0f", static_cast<double>(m.hil_stalls)));
        f.Skip(4);
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Link impairments (applied to both directions)", &st.open[2])) {
        f.y += 30;
        link::Impairment& im = m.link.imp;
        double drop = im.drop_prob * 100, cor = im.corrupt_prob * 100, lat = im.latency_s * 1000;
        if (ui.Drag(f.Row(), "Frame loss", &drop, 0, 90, 0.2, "%.1f", "%")) im.drop_prob = drop / 100;
        if (ui.Drag(f.Row(), "Bit errors (frames corrupted)", &cor, 0, 90, 0.2, "%.1f", "%")) im.corrupt_prob = cor / 100;
        if (ui.Drag(f.Row(), "One-way latency", &lat, 0, 500, 1, "%.0f", "ms")) im.latency_s = lat / 1000;
        if (ui.Button(f.Row(), im.blackout ? "Blackout in progress - click to restore" : "Blackout 10 s", im.blackout ? 4 : 2, true, "bo")) { if (im.blackout) { im.blackout = false; im.blackout_until = -1; } else m.Blackout(10); }
        if (ui.Button(f.Row(), "Reset impairments", 0, true, "ri")) im = link::Impairment();
    } else f.y += 30;
    if (ui.Section(f.x, f.y, f.w, "Command authentication", &st.open[3])) {
        f.y += 30;
        char b[64]; std::snprintf(b, sizeof b, "%02x%02x%02x%02x...", m.gs.key[0], m.gs.key[1], m.gs.key[2], m.gs.key[3]);
        KeyVal(ui, f, "shared key (first bytes)", b, P.text_primary);
        KeyVal(ui, f, "tag", "HMAC-SHA256 truncated to 64 bit", P.text_primary);
        KeyVal(ui, f, "replay protection", "monotonic counter", P.text_primary);
        KeyVal(ui, f, "next command counter", Fmt("%.0f", static_cast<double>(m.gs.counter + 1)), P.text_primary);
        f.y += ui.Para(f.x + 2, f.y, f.w - 4, "The default development key is public: change FswParams::key and firmware/esp32/include/key.h.", P.warning, kSmall) + 4;
    } else f.y += 30;
    EndScroll(c, f);
    ui.PopClip();
}

// ------------------------------------------------------------------------------------ Validation
namespace {
void StartValidation(Shared& sh, uint64_t seed, int which, int mc_runs) {   // which: -2 all, -1 monte carlo only, >=0 one scenario
    ValidationState& v = sh.val;
    if (v.running) return;
    if (v.worker.joinable()) v.worker.join();
    v.running = true;
    v.cancel = false;
    v.done = 0;
    const auto& cat = validation::Catalog();
    v.total = which == -2 ? static_cast<int>(cat.size()) + 1 : (which == -1 ? 1 : 1);
    v.worker = std::thread([&v, seed, which, mc_runs]() {
        const auto& cat = validation::Catalog();
        auto put = [&](validation::Result r) {
            std::lock_guard<std::mutex> lk(v.mu);
            for (auto& e : v.results) if (e.id == r.id) { e = r; return; }
            v.results.push_back(std::move(r));
        };
        if (which >= 0 && which < static_cast<int>(cat.size())) { if (!v.cancel) { { std::lock_guard<std::mutex> lk(v.mu); v.current = cat[which].title; } put(cat[which].run(seed)); v.done++; } }
        else {
            if (which == -2) for (const auto& s : cat) { if (v.cancel) break; { std::lock_guard<std::mutex> lk(v.mu); v.current = s.title; } put(s.run(seed)); v.done++; }
            { std::lock_guard<std::mutex> lk(v.mu); v.current = "Monte Carlo"; }
            if (!v.cancel) { put(validation::RunMonteCarlo(mc_runs, seed, nullptr, &v.cancel)); v.done++; }
        }
        { std::lock_guard<std::mutex> lk(v.mu); v.current.clear(); }
        v.running = false;
    });
}
}  // namespace

void DrawValidation(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    BeginScroll(c);
    ui.PushClip(c.body);
    Form f(c);
    ValidationState& v = c.sh.val;
    const auto& cat = validation::Catalog();
    bool busy = v.running;
    {
        Rect r = f.Row(28);
        if (ui.Button({r.x, r.y, 120, 26}, "Run all", 1, !busy, "ra")) StartValidation(c.sh, c.m.seed, -2, v.mc_runs);
        double n = v.mc_runs;
        if (ui.Drag({r.x + 128, r.y, 120, 26}, "MC runs", &n, 5, 200, 0.3, "%.0f")) v.mc_runs = static_cast<int>(n);
        if (ui.Button({r.x + 256, r.y, 130, 26}, "Monte Carlo", 0, !busy, "mc")) StartValidation(c.sh, c.m.seed, -1, v.mc_runs);
        if (ui.Button({r.r() - 100, r.y, 100, 26}, "Export JSON", 0, true, "ex")) {
            std::lock_guard<std::mutex> lk(v.mu);
            std::ofstream("validation_report.json") << validation::ToJson(v.results, c.m.seed);
            c.m.gs.AddLog(c.m.time(), 0, "Validation report written to validation_report.json", false, 2);
        }
    }
    if (busy) {
        Rect r = f.Row(20);
        std::string cur; { std::lock_guard<std::mutex> lk(v.mu); cur = v.current; }
        ui.Bar({r.x, r.y + 6, r.w, 8}, v.total > 0 ? static_cast<float>(v.done) / v.total : 0.0f, P.accent);
        ui.Text(r.x, r.y + 18, "running: " + cur, P.text_muted, kSmall);
        if (ui.Button({r.r() - 80, r.y + 14, 80, 22}, v.cancel ? "Stopping..." : "Cancel", 2, !v.cancel, "cx")) v.cancel = true;
        f.y += 22;
    }
    std::vector<validation::Result> res; { std::lock_guard<std::mutex> lk(v.mu); res = v.results; }
    int pass = 0; for (auto& r : res) pass += r.pass;
    if (!res.empty()) ui.Text(f.x + 2, f.y, std::to_string(pass) + " / " + std::to_string(res.size()) + " scenarios passing", pass == static_cast<int>(res.size()) ? P.success : P.warning, kFont, Face::Bold);
    f.y += 22;
    auto find = [&](const std::string& id) -> const validation::Result* { for (auto& r : res) if (r.id == id) return &r; return nullptr; };
    std::vector<std::pair<std::string, std::string>> rows;
    for (auto& s : cat) rows.push_back({s.id, s.title});
    rows.push_back({"monte_carlo", "Monte Carlo (random initial conditions)"});
    for (size_t i = 0; i < rows.size(); ++i) {
        const validation::Result* r = find(rows[i].first);
        Rect row{f.x, f.y, f.w, 30}; f.y += 33;
        bool expanded = st.sel == static_cast<int>(i) && st.tab == 1;
        ui.PushId(static_cast<uint32_t>(i + 1));
        bool hot = ui.Hot(row, ui.Id("row"));
        ui.Fill(row, hot ? P.surface_hover : P.surface_alt, 5);
        UiColor col = !r ? P.text_faint : (r->pass ? P.success : P.danger);
        ui.Led(row.x + 14, row.cy(), 4, col, r != nullptr);
        ui.Text(row.x + 30, row.y + 8, ui.Fit(rows[i].second, row.w - 220), P.text_primary);
        if (r) {
            ui.Text(row.r() - 300, row.y + 9, Fmt("%.0f s sim / %.1f s", r->sim_s, r->wall_s), P.text_faint, kSmall);
            const char* tag = r->pass ? "PASS" : "FAIL";
            ui.Text(row.r() - 138, row.y + 8, tag, col, kFont, Face::Bold);
        }
        Rect run{row.r() - 66, row.y + 3, 60, 24};
        bool is_mc = rows[i].first == "monte_carlo";
        if (ui.Button(run, "Run", 0, !busy, "run")) StartValidation(c.sh, c.m.seed, is_mc ? -1 : static_cast<int>(i), v.mc_runs);
        Rect click{row.x, row.y, row.w - 74, row.h};
        if (ui.Hot(click, ui.Id("row")) && ui.in.pressed) { st.sel = static_cast<int>(i); st.tab = expanded ? 0 : 1; }
        ui.PopId();
        if (expanded && r) {
            for (const auto& mt : r->metrics) {
                Rect mr{f.x + 12, f.y, f.w - 12, 18}; f.y += 18;
                ui.Led(mr.x + 6, mr.cy(), 2.4f, mt.pass ? P.success : P.danger);
                ui.Text(mr.x + 18, mr.y + 2, ui.Fit(mt.name, mr.w * 0.52f), P.text_muted, kSmall);
                std::string val = Fmt("%.4g", mt.value) + " " + mt.unit;
                ui.Text(mr.x + mr.w * 0.56f, mr.y + 2, val, mt.pass ? P.text_primary : P.danger, kSmall, Face::Mono);
                ui.Text(mr.r() - 4 - ui.TextW(mt.criterion, kSmall), mr.y + 2, mt.criterion, P.text_faint, kSmall);
            }
            if (!r->note.empty()) { ui.Text(f.x + 12, f.y, r->note, P.text_faint, kSmall); f.y += 18; }
            f.y += 6;
        } else if (expanded) { ui.Text(f.x + 12, f.y, cat.size() > i ? cat[i].description : "Not run yet", P.text_faint, kSmall); f.y += 20; }
    }
    if (st.tab == 1 && st.sel >= 0 && st.sel < static_cast<int>(cat.size())) { /* description shown in the placeholder above when not run */ }
    f.y += ui.Para(f.x + 2, f.y + 6, f.w - 4, "Click a scenario to see its metrics. The same scenarios run headless as `perigee_validate`.", P.text_faint, kSmall) + 10;
    EndScroll(c, f);
    ui.PopClip();
}

// ------------------------------------------------------------------------------------ Diagnostics
void DrawDiagnostics(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P;
    BeginScroll(c);
    ui.PushClip(c.body);
    Form f(c);
    const TelemetryMsg& tm = c.m.gs.tm;
    bool have = c.m.gs.have_tm;
    auto health = [&](const char* name, int level, const std::string& detail) {   // 0 ok, 1 warn, 2 bad
        Rect r{f.x, f.y, f.w, 30}; f.y += 33;
        UiColor col = level == 0 ? P.success : (level == 1 ? P.warning : P.danger);
        ui.Fill(r, A(col, 0.08f), 5);
        ui.Led(r.x + 14, r.cy(), 4.2f, col);
        ui.Text(r.x + 30, r.y + 8, name, P.text_primary, kFont, Face::Bold);
        ui.Text(r.r() - 8 - ui.TextW(detail, kSmall, Face::Mono), r.y + 9, detail, P.text_muted, kSmall, Face::Mono);
    };
    if (!have) { ui.Text(f.x, f.y, "Waiting for telemetry...", P.text_muted); ui.PopClip(); return; }
    float sig = std::max(tm.sigma_deg.x, std::max(tm.sigma_deg.y, tm.sigma_deg.z));
    health("Attitude determination", (tm.faults_active & (kFaultEkfDiverged | kFaultGyroStuck | kFaultGyroRange)) ? 2 : ((tm.faults_active & (kFaultStReject | kFaultSunReject | kFaultMagReject | kFaultStLost)) ? 1 : 0), Fmt("sigma %.3f deg", sig));
    health("Attitude control", (tm.faults_active & kFaultAttErr) ? 2 : (tm.att_err_deg > 1.0f && tm.mode >= kModeSun ? 1 : 0), Fmt("error %.3f deg", tm.att_err_deg));
    double hfrac = std::max(std::fabs(tm.wheel_w.x), std::max(std::fabs(tm.wheel_w.y), std::fabs(tm.wheel_w.z))) / c.m.world.sc.wheel.w_max;
    health("Reaction wheels", (tm.faults_active & (kFaultWheelStuck | kFaultWheelOverspeed)) ? 2 : ((tm.faults_active & kFaultWheelSat) ? 1 : 0), Fmt("peak %.0f %% of max speed", hfrac * 100));
    health("Communications", (tm.faults_active & kFaultSensTimeout) ? 2 : ((tm.faults_active & kFaultCrcBurst) ? 1 : 0), Fmt("RTT %.1f ms", c.m.link.stats.rtt_ms));
    health("Security", (tm.faults_active & kFaultAuthBurst) ? 1 : 0, Fmt("%.0f rejected", static_cast<double>(tm.cmd_auth_fail + tm.cmd_replay)));
    health("Flight computer", (tm.faults_active & kFaultLoopOverrun) ? 2 : 0, Fmt("step %.0f us (max %.0f)", tm.loop_us, tm.loop_us_max));
    f.Skip(6);
    ui.Text(f.x + 2, f.y, "Computer", P.accent_text, kFont, Face::Bold); f.y += 22;
    {
        Rect r{f.x, f.y, f.w, 14}; f.y += 20;
        ui.Text(r.x, r.y, "CPU load (step / period)", P.text_muted, kSmall);
        Rect b{r.x + 150, r.y + 2, r.w - 200, 10};
        ui.Bar(b, tm.cpu_permille / 1000.0f, tm.cpu_permille > 500 ? P.danger : P.accent);
        ui.Text(b.r() + 8, r.y, Fmt("%.1f %%", tm.cpu_permille / 10.0), P.text_primary, kSmall, Face::Mono);
    }
    KeyVal(ui, f, "uptime", FormatDuration(tm.uptime_ms / 1000.0), P.text_primary);
    KeyVal(ui, f, "free heap", tm.heap_free ? Fmt("%.1f kB", tm.heap_free / 1024.0) : "n/a (host)", P.text_primary);
    KeyVal(ui, f, "sensor packets processed", Fmt("%.0f", static_cast<double>(tm.sens_rx)), P.text_primary);
    KeyVal(ui, f, "telemetry packets received", Fmt("%.0f", static_cast<double>(c.m.gs.tm_count)), P.text_primary);
    f.Skip(6);
    ui.Text(f.x + 2, f.y, "Estimator", P.accent_text, kFont, Face::Bold); f.y += 22;
    KeyVal(ui, f, "innovation: star tracker [deg]", Fmt("%.4f", tm.innov_st_deg), P.text_primary);
    KeyVal(ui, f, "innovation: sun sensor [deg]", Fmt("%.4f", tm.innov_sun_deg), P.text_primary);
    KeyVal(ui, f, "innovation: magnetometer [deg]", Fmt("%.4f", tm.innov_mag_deg), P.text_primary);
    KeyVal(ui, f, "bias 1-sigma [deg/s]", Fmt("%.5f", tm.bias_sigma_dps), P.text_primary);
    EndScroll(c, f);
    ui.PopClip();
}

// ------------------------------------------------------------------------------------ Planner
namespace {
struct PlanCache {
    double t_stamp = -1e9; int site = -1; float horizon = 0;
    std::vector<std::pair<double, double>> eclipse;
    std::vector<sim::Pass> passes;
};
}  // namespace

void DrawPlanner(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    static std::unordered_map<int, PlanCache> cache;
    PlanCache& pc = cache[c.area.id];
    BeginScroll(c);
    ui.PushClip(c.body);
    Form f(c);
    Mission& m = c.m;
    // controls
    std::vector<std::string> names; for (auto& s : kSites) names.push_back(s.name);
    static const std::vector<std::string> hz = {"3 hours", "6 hours", "12 hours", "24 hours"};
    static const float hv[] = {3, 6, 12, 24};
    int site = std::clamp(static_cast<int>(st.d[0]), 0, 5), hi = std::clamp(static_cast<int>(st.d[1]), 0, 3);
    {
        Flow tf({f.x, f.y, f.w, kRow});
        Rect l1 = tf.Next(ui.TextW("Ground station", kSmall) + 6); ui.Text(l1.x + 2, l1.y + 6, "Ground station", P.text_muted, kSmall);
        site = ui.Dropdown(tf.Next(150), names, site, "gs");
        Rect l2 = tf.Next(ui.TextW("Horizon", kSmall) + 6); ui.Text(l2.x + 2, l2.y + 6, "Horizon", P.text_muted, kSmall);
        hi = ui.Dropdown(tf.Next(100), hz, hi == 0 && st.d[1] == 0 ? 1 : hi, "hz");
        st.d[0] = site; st.d[1] = hi;
        f.y = tf.Bottom() + 6;
    }
    float horizon = hv[hi] * 3600.0f;
    if (std::fabs(m.time() - pc.t_stamp) > 120 || pc.site != site || pc.horizon != horizon) {
        pc.t_stamp = m.time(); pc.site = site; pc.horizon = horizon;
        sim::OrbitState os{m.world.truth.r, m.world.truth.v};
        sim::GroundSite gs{kSites[site].name, kSites[site].lat, kSites[site].lon, kSites[site].alt, 5.0};
        pc.passes = sim::PredictPasses(os, m.world.truth.jd, gs, horizon, 20.0);
        pc.eclipse.clear();
        sim::Elements el0 = sim::StateToElements(os.r, os.v);
        bool in = false; double t0 = 0;
        for (double t = 0; t <= horizon; t += 30.0) {
            sim::OrbitState s = sim::ElementsToState(sim::PropagateElements(el0, t));
            bool e = InEclipse(s.r, SunDirectionEci(m.world.truth.jd + t / 86400.0));
            if (e && !in) { in = true; t0 = t; }
            if (!e && in) { in = false; pc.eclipse.push_back({t0, t}); }
        }
        if (in) pc.eclipse.push_back({t0, horizon});
    }
    // timeline lanes
    Rect tl = f.Row(92);
    ui.Fill(tl, P.bg, 5);
    float lx = tl.x + 62, lw = tl.w - 72;
    auto X = [&](double t) { return lx + static_cast<float>(t / horizon) * lw; };
    const char* lanes[3] = {"Eclipse", "Passes", "Plan"};
    for (int i = 0; i < 3; ++i) { float y = tl.y + 8 + i * 24; ui.Text(tl.x + 8, y + 4, lanes[i], P.text_muted, kSmall); ui.Fill({lx, y, lw, 20}, P.surface_alt, 3); }
    for (auto& e : pc.eclipse) ui.Fill({X(e.first), tl.y + 8, std::max(2.0f, X(e.second) - X(e.first)), 20}, Rgb(0.25f, 0.28f, 0.45f, 0.95f), 3);
    for (auto& p : pc.passes) ui.Fill({X(p.aos), tl.y + 32, std::max(2.0f, X(p.los) - X(p.aos)), 20}, A(P.success, 0.5f + 0.5f * static_cast<float>(p.max_el / (kPiT<double> / 2))), 3);
    for (auto& it : m.gs.plan) { double dt = it.t - m.time(); if (dt >= 0 && dt <= horizon) { ui.Fill({X(dt) - 1.5f, tl.y + 56, 3, 20}, it.done ? P.text_faint : P.accent_text, 1); } }
    // ticks
    float step_h = hv[hi] <= 6 ? 1.0f : (hv[hi] <= 12 ? 2.0f : 4.0f);
    for (float h = 0; h <= hv[hi] + 0.01f; h += step_h) { float x = X(h * 3600.0); ui.VLine(x, tl.y + 8, 72, A(P.border, 0.5f)); ui.Text(x + 2, tl.y + 78, h == 0 ? "now" : "+" + Fmt("%.0f", h) + "h", P.text_faint, kSmall); }
    if (ui.Hovering(tl)) {
        double t = (ui.in.mouse_x - lx) / lw * horizon;
        if (t >= 0 && t <= horizon) { ui.VLine(ui.in.mouse_x, tl.y + 4, 80, A(P.accent_text, 0.8f)); ui.Text(std::min(ui.in.mouse_x + 6, tl.r() - 80), tl.y - 0, "+" + FormatDuration(t), P.accent_text, kSmall); }
    }
    // pass table
    f.Skip(4);
    ui.Text(f.x + 2, f.y, ui.Fit("Passes over " + std::string(kSites[site].name) + " (elevation > 5 deg)", f.w - 4, kFont), P.accent_text, kFont, Face::Bold); f.y += 22;
    int shown = 0;
    for (auto& p : pc.passes) {
        if (shown++ >= 8) break;
        double aos = p.aos - (m.time() - pc.t_stamp), los = p.los - (m.time() - pc.t_stamp);
        Rect r{f.x, f.y, f.w, 24}; f.y += 26;
        ui.Fill(r, shown % 2 ? A(P.surface_alt, 0.6f) : A(P.surface_alt, 0.25f), 4);
        bool live = aos <= 0 && los > 0;
        ui.Text(r.x + 8, r.y + 5, live ? "NOW" : "AOS +" + FormatDuration(std::max(0.0, aos)), live ? P.success : P.text_primary, kSmall, Face::Mono);
        ui.Text(r.x + 120, r.y + 5, Fmt("duration %.0f s", los - aos > 0 ? p.los - p.aos : 0.0), P.text_muted, kSmall);
        ui.Text(r.x + 240, r.y + 5, Fmt("max elevation %.0f deg", p.max_el * kRad2Deg), P.text_muted, kSmall);
        Rect b{r.r() - 136, r.y + 1, 132, 22};
        if (ui.Button(b, "Schedule tracking", 0, true, (std::string("sch") + std::to_string(shown)).c_str())) {
            ground::PlanItem a; a.t = m.time() + std::max(0.0, aos - 30); a.kind = ground::PK_TARGET_TRACK; a.a = kSites[site].lat; a.b = kSites[site].lon; m.gs.plan.push_back(a);
            ground::PlanItem z; z.t = m.time() + los + 5; z.kind = ground::PK_MODE; z.a = kModeNadir; m.gs.plan.push_back(z);
        }
    }
    if (pc.passes.empty()) { ui.Text(f.x + 4, f.y, "no passes in this horizon", P.text_faint, kSmall); f.y += 20; }
    // plan editor
    f.Skip(8);
    ui.Text(f.x + 2, f.y, "Scheduled commands (executed automatically at mission time)", P.accent_text, kFont, Face::Bold); f.y += 24;
    std::vector<std::string> kinds; for (int k = 0; k < ground::PK_COUNT; ++k) kinds.push_back(ground::PlanKindName(k));
    static const std::vector<std::string> modes = {"BOOT", "SAFE", "DETUMBLE", "SUN POINT", "NADIR", "INERTIAL", "TRACK"};
    std::vector<std::string> fnames; for (int k = 0; k < sim::kFkCount; ++k) fnames.push_back(sim::FaultCatalog(k).name);
    int del = -1;
    for (size_t i = 0; i < m.gs.plan.size(); ++i) {
        auto& it = m.gs.plan[i];
        ui.PushId(static_cast<uint32_t>(i + 100));
        Rect r{f.x, f.y, f.w, 26}; f.y += 30;
        ui.Fill(r, it.done ? A(P.surface_alt, 0.3f) : A(P.surface_alt, 0.7f), 4);
        ui.Led(r.x + 10, r.cy(), 3.2f, it.done ? P.success : P.warning, !it.done);
        ui.Drag({r.x + 20, r.y + 1, 100, 24}, "T+", &it.t, 0, 1e6, 1, "%.0f", "s");
        int kd = ui.Dropdown({r.x + 126, r.y + 1, 168, 24}, kinds, it.kind, "kind");
        it.kind = kd;
        float px = r.x + 300; float pw = r.r() - 34 - px;
        switch (it.kind) {
            case ground::PK_MODE: { int mi = ui.Dropdown({px, r.y + 1, std::min(pw, 140.0f), 24}, modes, static_cast<int>(it.a), "mode"); it.a = mi; break; }
            case ground::PK_POINT_EULER: ui.Drag({px, r.y + 1, pw / 3 - 2, 24}, "R", &it.a, -180, 180, 0.5, "%.0f"); ui.Drag({px + pw / 3, r.y + 1, pw / 3 - 2, 24}, "P", &it.b, -89, 89, 0.5, "%.0f"); ui.Drag({px + 2 * pw / 3, r.y + 1, pw / 3 - 2, 24}, "Y", &it.c, -180, 180, 0.5, "%.0f"); break;
            case ground::PK_TARGET_TRACK: ui.Drag({px, r.y + 1, pw / 2 - 2, 24}, "Lat", &it.a, -90, 90, 0.2, "%.1f"); ui.Drag({px + pw / 2, r.y + 1, pw / 2 - 2, 24}, "Lon", &it.b, -180, 180, 0.2, "%.1f"); break;
            case ground::PK_CONTROLLER: { static const std::vector<std::string> cs = {"PID", "LQR"}; it.a = ui.Dropdown({px, r.y + 1, 90, 24}, cs, static_cast<int>(it.a), "ctl"); break; }
            case ground::PK_FAULT_ON: { it.a = ui.Dropdown({px, r.y + 1, pw - 6, 24}, fnames, static_cast<int>(it.a), "fl"); break; }
            case ground::PK_FAULT_OFF: { it.a = ui.Dropdown({px, r.y + 1, pw - 6, 24}, fnames, static_cast<int>(it.a), "fl"); break; }
            case ground::PK_IMPULSE: ui.Drag({px, r.y + 1, std::min(pw, 150.0f), 24}, "Impulse", &it.a, 1, 100, 0.2, "%.0f", "mNms"); break;
            case ground::PK_BLACKOUT: ui.Drag({px, r.y + 1, std::min(pw, 150.0f), 24}, "Duration", &it.a, 1, 120, 0.2, "%.0f", "s"); break;
            default: break;
        }
        if (ui.Button({r.r() - 28, r.y + 1, 26, 24}, "x", 3, true, "del")) del = static_cast<int>(i);
        ui.PopId();
    }
    if (del >= 0) m.gs.plan.erase(m.gs.plan.begin() + del);
    {
        Rect r = f.Row();
        if (ui.Button({r.x, r.y, 130, 24}, "Add command", 1, true, "add")) { ground::PlanItem it; it.t = std::ceil(m.time() / 10) * 10 + 60; m.gs.plan.push_back(it); }
        if (ui.Button({r.x + 138, r.y, 110, 24}, "Reset 'done'", 0, true, "rd")) for (auto& it : m.gs.plan) it.done = it.t <= m.time();
        if (ui.Button({r.x + 256, r.y, 100, 24}, "Clear all", 0, true, "ca")) m.gs.plan.clear();
    }
    EndScroll(c, f);
    ui.PopClip();
}

}  // namespace nt::studio
