// Console, Fault Reports and Command Interface editors + shared helpers.
#include <cstring>
#include <sstream>

#include "studio/editor.h"

namespace nt::studio {
using namespace sc;

// ------------------------------------------------------------------------------------ helpers
std::string FormatDuration(double s) {
    int t = static_cast<int>(s);
    char b[48];
    if (t >= 3600) std::snprintf(b, sizeof b, "%d:%02d:%02d", t / 3600, (t / 60) % 60, t % 60);
    else std::snprintf(b, sizeof b, "%02d:%02d.%d", t / 60, t % 60, static_cast<int>((s - t) * 10));
    return b;
}
std::string FormatUtc(double jd) {
    double z = std::floor(jd + 0.5), f = jd + 0.5 - z;
    double a = z;
    if (z >= 2299161) { double al = std::floor((z - 1867216.25) / 36524.25); a = z + 1 + al - std::floor(al / 4); }
    double bb = a + 1524, c = std::floor((bb - 122.1) / 365.25), d = std::floor(365.25 * c), e = std::floor((bb - d) / 30.6001);
    int day = static_cast<int>(bb - d - std::floor(30.6001 * e));
    int mon = static_cast<int>(e < 14 ? e - 1 : e - 13), yr = static_cast<int>(mon > 2 ? c - 4716 : c - 4715);
    int secs = static_cast<int>(f * 86400.0 + 0.5);
    char b[64];
    std::snprintf(b, sizeof b, "%04d-%02d-%02d %02d:%02d:%02d", yr, mon, day, secs / 3600 % 24, secs / 60 % 60, secs % 60);
    return b;
}

namespace {


// scrolling form helper
struct Form {
    Ui& ui; float x, w, y, y0; float label_w = 0;
    Form(EditorCtx& c, float pad = 10) : ui(c.ui), x(c.body.x + pad), w(c.body.w - 2 * pad - 6), y(c.body.y + 8 - c.st.scroll), y0(c.body.y + 8) {}
    Rect Row(float h = kRow) { Rect r{x, y, w, h}; y += h + 5; return r; }
    Rect Half(int idx, float h = kRow) { float hw = (w - 6) / 2; return {x + idx * (hw + 6), y, hw, h}; }
    Rect Third(int idx, float h = kRow) { float tw = (w - 12) / 3; return {x + idx * (tw + 6), y, tw, h}; }
    Rect Quarter(int idx, float h = kRow) { float qw = (w - 18) / 4; return {x + idx * (qw + 6), y, qw, h}; }
    void Skip(float h = 5) { y += h; }
    void Label(const std::string& s) { y += ui.Para(x + 2, y + 1, w - 4, s, ui.P->text_muted, kSmall) + 3; }
    float ContentH() const { return y - y0 + 12; }
};
void BeginScroll(EditorCtx& c) { c.ui.Scroll(c.body, static_cast<float>(c.st.d[7]), &c.st.scroll); }
void EndScroll(EditorCtx& c, const Form& f) { c.st.d[7] = f.ContentH(); }

std::string Lower(std::string s) { for (auto& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch))); return s; }
std::vector<std::string> Tokens(const std::string& line) { std::istringstream is(line); std::vector<std::string> t; std::string w; while (is >> w) t.push_back(w); return t; }
bool Num(const std::vector<std::string>& t, size_t i, double* v) {
    if (i >= t.size()) return false;
    char* e = nullptr; double x = std::strtod(t[i].c_str(), &e);
    if (e == t[i].c_str()) return false;
    *v = x; return true;
}
}  // namespace

std::string RunConsoleCommand(Mission& m, const std::string& line, bool* ok) {
    *ok = true;
    auto t = Tokens(line);
    if (t.empty()) return "";
    std::string c = Lower(t[0]);
    double a = 0, b = 0, d = 0;
    auto bad = [&](const char* usage) { *ok = false; return std::string("usage: ") + usage; };
    if (c == "help" || c == "?") {
        return "commands:\n"
               "  mode safe|detumble|sun|nadir|inertial|track     point <roll> <pitch> <yaw>   track <lat> <lon> [alt]\n"
               "  ctrl pid|lqr   pid <kp> <ki> <kd>   lqr <q_ang> <q_rate> <r>   slew <deg/s> <deg/s2>\n"
               "  clear   filter reset   recover on|off   dump auto|force|inhibit   sensors gyro,st,sun,mag|all\n"
               "  fault <name> on|off [magnitude]   faults   impulse <mN m s>   blackout <s>\n"
               "  run   pause   reset   speed <x>   step <seconds>\n"
               "  attack forge|replay|tamper     link sil | link hil <port> [baud]";
    }
    if (c == "mode") {
        if (t.size() < 2) return bad("mode safe|detumble|sun|nadir|inertial|track");
        std::string n = Lower(t[1]);
        int md = n == "safe" ? kModeSafe : n == "detumble" ? kModeDetumble : n == "sun" ? kModeSun : n == "nadir" ? kModeNadir : n == "inertial" ? kModeInertial : n == "track" ? kModeTrack : -1;
        if (md < 0) return bad("mode safe|detumble|sun|nadir|inertial|track");
        m.CmdSetMode(md); return "sent";
    }
    if (c == "point") { if (!Num(t, 1, &a) || !Num(t, 2, &b) || !Num(t, 3, &d)) return bad("point <roll> <pitch> <yaw> (deg)"); m.CmdPointEuler(a, b, d); return "sent"; }
    if (c == "track") { double alt = 0; if (!Num(t, 1, &a) || !Num(t, 2, &b)) return bad("track <lat> <lon> [alt_m]"); Num(t, 3, &alt); m.CmdTarget(a, b, alt); m.CmdSetMode(kModeTrack); return "sent"; }
    if (c == "ctrl") { if (t.size() < 2) return bad("ctrl pid|lqr"); m.CmdController(Lower(t[1]) == "lqr"); return "sent"; }
    if (c == "pid") { if (!Num(t, 1, &a) || !Num(t, 2, &b) || !Num(t, 3, &d)) return bad("pid <kp> <ki> <kd>"); m.CmdPid(a, b, d); return "sent"; }
    if (c == "lqr") { if (!Num(t, 1, &a) || !Num(t, 2, &b) || !Num(t, 3, &d)) return bad("lqr <q_ang> <q_rate> <r>"); m.CmdLqr(a, b, d); return "sent"; }
    if (c == "slew") { if (!Num(t, 1, &a) || !Num(t, 2, &b)) return bad("slew <deg/s> <deg/s2>"); m.CmdSlew(a, b); return "sent"; }
    if (c == "clear") { m.CmdClearFaults(); return "sent"; }
    if (c == "filter") { m.CmdResetFilter(); return "sent"; }
    if (c == "recover") { m.CmdAutoRecover(t.size() < 2 || Lower(t[1]) != "off"); return "sent"; }
    if (c == "dump") { std::string n = t.size() > 1 ? Lower(t[1]) : "auto"; m.CmdMomDump(n == "force" ? 1 : n == "inhibit" ? 2 : 0); return "sent"; }
    if (c == "sensors") {
        uint8_t mask = 0;
        std::string s = t.size() > 1 ? Lower(t[1]) : "all";
        if (s == "all") mask = kEnAll; else { if (s.find("gyro") != std::string::npos) mask |= kEnGyro; if (s.find("st") != std::string::npos) mask |= kEnStarTracker; if (s.find("sun") != std::string::npos) mask |= kEnSun; if (s.find("mag") != std::string::npos) mask |= kEnMag; }
        m.CmdSensorMask(mask); return "sent";
    }
    if (c == "faults") { std::string s = "fault names:"; for (int i = 0; i < sim::kFkCount; ++i) s += std::string(" ") + sim::FaultCatalog(i).key; return s; }
    if (c == "fault") {
        if (t.size() < 3) return bad("fault <name> on|off [magnitude]");
        for (int i = 0; i < sim::kFkCount; ++i) if (Lower(t[1]) == sim::FaultCatalog(i).key) {
            if (Num(t, 3, &a)) m.fault_mag[i] = a;
            m.InjectFault(i, Lower(t[2]) == "on"); return "ok";
        }
        *ok = false; return "unknown fault (type 'faults')";
    }
    if (c == "impulse") { if (!Num(t, 1, &a)) a = 10; m.Impulse(a); return "ok"; }
    if (c == "blackout") { if (!Num(t, 1, &a)) a = 10; m.Blackout(a); return "ok"; }
    if (c == "run") { m.running = true; return "running"; }
    if (c == "pause") { m.running = false; return "paused"; }
    if (c == "reset") { m.Reset(); return "reset"; }
    if (c == "speed") { if (!Num(t, 1, &a) || a <= 0 || a > 1000) return bad("speed <0.1..1000>"); m.speed = a; return "ok"; }
    if (c == "step") { if (!Num(t, 1, &a)) a = 1; bool was = m.running; m.running = true; m.RunFor(std::min(a, 600.0)); m.running = was; return "stepped"; }
    if (c == "attack") {
        std::string n = t.size() > 1 ? Lower(t[1]) : "";
        if (n == "forge") m.SendForged(); else if (n == "replay") m.SendReplay(); else if (n == "tamper") m.SendTampered(); else return bad("attack forge|replay|tamper");
        return "sent (watch the acknowledgement)";
    }
    if (c == "link") {
        if (t.size() > 1 && Lower(t[1]) == "sil") { m.Reset(); return "software-in-the-loop"; }
        if (t.size() > 2 && Lower(t[1]) == "hil") { double baud = 921600; Num(t, 3, &baud); if (m.ConnectHil(t[2], static_cast<int>(baud))) return "connected"; *ok = false; return m.link_error; }
        return bad("link sil | link hil <port> [baud]");
    }
    *ok = false;
    return "unknown command '" + t[0] + "' (try 'help')";
}

// ------------------------------------------------------------------------------------ Console
void DrawConsole(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    Flow fl({c.body.x + 6, c.body.y + 4, c.body.w - 12, 24});
    auto chip = [&](const char* label, bool* v, UiColor col) {
        Rect r = fl.Next(ui.TextW(label) + 24, 22);
        if (ui.Button(r, label, *v ? 4 : 3, true, "flt")) *v = !*v;
        ui.Led(r.x + 8, r.cy(), 2.6f, col, *v);
    };
    chip("Info", &st.f_info, P.text_muted); chip("Warn", &st.f_warn, P.warning); chip("Critical", &st.f_crit, P.danger);
    chip("Security", &st.f_sec, Rgb(0.8f, 0.45f, 0.95f)); chip("Commands", &st.f_cmd, P.accent_text);
    { Rect r = fl.Next(ui.CheckW("follow"), 22); ui.Check(r.x, r.y + 2, "follow", &st.follow_log, nullptr); }
    // log
    float in_h = 30;
    Rect log{c.body.x + 6, fl.Bottom() + 4, c.body.w - 12, c.body.b() - (fl.Bottom() + 4) - in_h - 12};
    if (log.h < 20) return;
    ui.Fill(log, P.bg, 4);
    const auto& L = c.m.gs.log;
    std::vector<const ground::LogEntry*> rows;
    for (const auto& e : L) {
        bool show = e.kind == 1 ? st.f_cmd : (e.security ? st.f_sec : (e.sev >= 2 ? st.f_crit : (e.sev == 1 ? st.f_warn : st.f_info)));
        if (e.kind == 2) show = true;
        if (show) rows.push_back(&e);
    }
    const float lh = 16;
    float content = rows.size() * lh + 8;
    if (st.follow_log) st.scroll = std::max(0.0f, content - log.h);
    float before = st.scroll;
    ui.Scroll(log, content, &st.scroll);
    if (st.scroll < before - 0.5f) st.follow_log = false;
    ui.PushClip(log);
    int first = std::max(0, static_cast<int>(st.scroll / lh) - 1), last = std::min<int>(rows.size(), first + static_cast<int>(log.h / lh) + 3);
    for (int i = first; i < last; ++i) {
        const auto& e = *rows[i];
        float y = log.y + 4 + i * lh - st.scroll;
        char tstr[24]; std::snprintf(tstr, sizeof tstr, "%9.1f", e.t);
        UiColor col = e.kind == 1 ? P.accent_text : (e.kind == 2 ? P.text_muted : (e.security ? Rgb(0.82f, 0.5f, 0.98f) : SevColor(P, e.sev)));
        if (e.kind == 0 && e.sev == 0) col = P.text_primary;
        ui.Text(log.x + 8, y, tstr, P.text_faint, kSmall, Face::Mono);
        ui.Text(log.x + 72, y, e.text, col, kSmall + 1.5f > 12.5f ? kFont : kFont, Face::Mono);
    }
    ui.PopClip();
    // input
    Rect in{c.body.x + 6, log.b() + 6, c.body.w - 12, in_h};
    ui.Text(in.x + 4, in.y + 8, ">", P.accent_text, kFont, Face::Bold);
    Rect fld{in.x + 18, in.y, in.w - 18, in_h - 2};
    if (ui.Field(fld, &st.input, "type a command, e.g. 'mode nadir' or 'help'", false)) {
        std::string line = st.input;
        st.input.clear();
        ui.edit.SetText("");
        if (!line.empty()) {
            c.m.gs.AddLog(c.m.time(), 0, "$ " + line, false, 2);
            bool ok;
            std::string out = RunConsoleCommand(c.m, line, &ok);
            std::istringstream is(out);
            std::string ln;
            while (std::getline(is, ln)) if (!ln.empty()) c.m.gs.AddLog(c.m.time(), ok ? 0 : 1, "  " + ln, false, 2);
            st.follow_log = true;
        }
    }
}

// ------------------------------------------------------------------------------------ Faults
void DrawFaults(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    BeginScroll(c);
    ui.PushClip(c.body);
    Form f(c);
    const TelemetryMsg& tm = c.m.gs.tm;
    bool have = c.m.gs.have_tm;
    int active = 0, latched = 0;
    if (have) for (int i = 0; i < kFaultCount; ++i) { if (tm.faults_active & (1u << i)) ++active; if (tm.faults_latched & (1u << i)) ++latched; }
    {   // summary + actions
        Rect r = f.Row(34);
        ui.Fill(r, active ? A(P.danger, 0.14f) : A(P.success, 0.12f), 6);
        ui.Led(r.x + 16, r.cy(), 4.5f, active ? P.danger : P.success);
        std::string s = !have ? "No telemetry yet" : (active ? std::to_string(active) + " active, " + std::to_string(latched) + " latched" : (latched ? "Nominal, " + std::to_string(latched) + " latched" : "All nominal"));
        ui.Text(r.x + 32, r.y + 8.5f, s, active ? P.danger : P.text_primary, kFont, Face::Bold);
        Rect b{r.r() - 108, r.y + 5, 100, 24};
        if (ui.Button(b, "Clear latched", 0, have, "cl")) c.m.CmdClearFaults();
    }
    // table
    f.y += ui.Para(f.x + 4, f.y, f.w - 8, "Onboard fault detection, isolation and recovery (FDIR)", P.text_muted, kSmall) + 4;
    for (int i = 0; i < kFaultCount; ++i) {
        Rect r{f.x, f.y, f.w, 24}; f.y += 25;
        bool act = have && (tm.faults_active & (1u << i)), lat = have && (tm.faults_latched & (1u << i));
        if (act) ui.Fill(r, A(P.danger, 0.10f), 4); else if (i % 2 == 0) ui.Fill(r, A(P.surface_alt, 0.55f), 4);
        ui.Led(r.x + 12, r.cy(), 3.6f, act ? P.danger : (lat ? P.warning : P.success), act || lat);
        ui.Text(r.x + 28, r.y + 5, ground::FaultName(i), act ? P.text_primary : P.text_muted);
        const char* state = act ? "ACTIVE" : (lat ? "latched" : "ok");
        ui.Text(r.r() - 8 - ui.TextW(state, kSmall, act ? Face::Bold : Face::Regular), r.y + 6, state, act ? P.danger : (lat ? P.warning : P.text_faint), kSmall, act ? Face::Bold : Face::Regular);
    }
    f.Skip(8);
    ui.Text(f.x + 4, f.y, "Fault and mode history", P.text_muted, kSmall); f.y += 20;
    int shown = 0;
    const auto& L = c.m.gs.log;
    for (auto it = L.rbegin(); it != L.rend() && shown < 40; ++it) {
        bool mode_ev = it->text.rfind("Mode ", 0) == 0 || it->text.find("SAFE") != std::string::npos || it->text.find("recovery") != std::string::npos;
        if (it->kind != 0 || !(it->sev >= 1 || mode_ev)) continue;
        char t[24]; std::snprintf(t, sizeof t, "%8.1f", it->t);
        ui.Text(f.x + 4, f.y, t, P.text_faint, kSmall, Face::Mono);
        ui.Text(f.x + 70, f.y, ui.Fit(it->text, f.w - 76), it->security ? Rgb(0.82f, 0.5f, 0.98f) : SevColor(P, it->sev), kSmall);
        f.y += 17; ++shown;
    }
    if (!shown) { ui.Text(f.x + 4, f.y, "(nothing to report)", P.text_faint, kSmall); f.y += 17; }
    EndScroll(c, f);
    ui.PopClip();
    (void)st;
}

// ------------------------------------------------------------------------------------ Command interface
void DrawCommand(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    BeginScroll(c);
    ui.PushClip(c.body);
    Form f(c);
    Mission& m = c.m;
    const TelemetryMsg& tm = m.gs.tm;
    bool have = m.gs.have_tm;
    int cur_mode = have ? tm.mode : -1;

    if (ui.Section(f.x, f.y, f.w, "Spacecraft mode", &st.open[0])) {
        f.y += 30;
        const struct { int mode; const char* name; } modes[] = {{kModeSafe, "Safe"}, {kModeDetumble, "Detumble"}, {kModeSun, "Sun point"}, {kModeNadir, "Nadir"}, {kModeInertial, "Inertial"}, {kModeTrack, "Track target"}};
        for (int i = 0; i < 6; ++i) {
            Rect r = f.Third(i % 3);
            bool on = cur_mode == modes[i].mode;
            if (ui.Button(r, modes[i].name, on ? 4 : 0, true, "md")) m.CmdSetMode(modes[i].mode);
            if (on) ui.Led(r.x + 10, r.cy(), 2.4f, ModeColor(modes[i].mode));
            if (i % 3 == 2) f.y += kRow + 5;
        }
        f.Skip(4);
    } else f.y += 30;

    if (ui.Section(f.x, f.y, f.w, "Attitude manoeuvre", &st.open[1])) {
        f.y += 30;
        f.Label("Inertial attitude target (roll, pitch, yaw)");
        ui.Drag(f.Third(0), "Roll", &st.d[0], -180, 180, 0.5, "%.1f", "deg");
        ui.Drag(f.Third(1), "Pitch", &st.d[1], -89, 89, 0.5, "%.1f", "deg");
        ui.Drag(f.Third(2), "Yaw", &st.d[2], -180, 180, 0.5, "%.1f", "deg");
        f.y += kRow + 5;
        if (ui.Button(f.Row(), "Slew to attitude (eigen-axis, rate-limited)", 1, true, "sl")) m.CmdPointEuler(st.d[0], st.d[1], st.d[2]);
        f.Label("Ground target tracking (latitude, longitude, altitude)");
        std::vector<std::string> names; for (auto& s : kSites) names.push_back(s.name);
        int sel = std::clamp(static_cast<int>(st.d[6]), 0, 5);
        int ns = ui.Dropdown(f.Row(), names, sel, "site");
        if (ns != sel || (st.d[3] == 0 && st.d[4] == 0 && st.d[5] == 0)) { st.d[6] = ns; st.d[3] = kSites[ns].lat; st.d[4] = kSites[ns].lon; st.d[5] = kSites[ns].alt; }
        ui.Drag(f.Third(0), "Lat", &st.d[3], -90, 90, 0.2, "%.2f", "deg");
        ui.Drag(f.Third(1), "Lon", &st.d[4], -180, 180, 0.3, "%.2f", "deg");
        ui.Drag(f.Third(2), "Alt", &st.d[5], 0, 5000, 5, "%.0f", "m");
        f.y += kRow + 5;
        if (ui.Button(f.Row(), "Point payload (+Z) at target and track", 0, true, "tr")) { m.CmdTarget(st.d[3], st.d[4], st.d[5]); m.CmdSetMode(kModeTrack); }
        f.Skip(4);
    } else f.y += 30;

    if (ui.Section(f.x, f.y, f.w, "Control law", &st.open[2])) {
        f.y += 30;
        int ct = have ? tm.ctrl : 1;
        if (ui.Button(f.Half(0), "LQR", ct == kCtrlLqr ? 4 : 0, true, "ctl1")) m.CmdController(kCtrlLqr);
        if (ui.Button(f.Half(1), "PID", ct == kCtrlPid ? 4 : 0, true, "ctl0")) m.CmdController(kCtrlPid);
        f.y += kRow + 5;
        f.Label("PID gains (per unit inertia: kp [1/s2], ki [1/s3], kd [1/s])");
        ui.Drag(f.Third(0), "kp", &c.m.gains.kp, 0.01, 3, 0.002, "%.3f");
        ui.Drag(f.Third(1), "ki", &c.m.gains.ki, 0, 0.2, 0.0005, "%.4f");
        ui.Drag(f.Third(2), "kd", &c.m.gains.kd, 0.05, 6, 0.005, "%.3f");
        f.y += kRow + 5;
        if (ui.Button(f.Row(), "Upload PID gains", 0, true, "pidup")) m.CmdPid(c.m.gains.kp, c.m.gains.ki, c.m.gains.kd);
        f.Label("LQR weights: angle, rate, torque (closed-form Riccati on board)");
        ui.Drag(f.Third(0), "Q ang", &c.m.gains.qa, 1, 5000, 2, "%.0f");
        ui.Drag(f.Third(1), "Q rate", &c.m.gains.qr, 0, 500, 0.5, "%.1f");
        ui.Drag(f.Third(2), "R", &c.m.gains.r, 100, 1e6, 500, "%.0f");
        f.y += kRow + 5;
        if (ui.Button(f.Row(), "Upload LQR weights", 0, true, "lqrup")) m.CmdLqr(c.m.gains.qa, c.m.gains.qr, c.m.gains.r);
        f.Label("Slew limits");
        ui.Drag(f.Half(0), "Max rate", &c.m.gains.slew_w, 0.1, 5, 0.01, "%.2f", "deg/s");
        ui.Drag(f.Half(1), "Max accel", &c.m.gains.slew_a, 0.05, 3, 0.005, "%.2f", "deg/s2");
        f.y += kRow + 5;
        if (ui.Button(f.Row(), "Upload slew limits", 0, true, "slewup")) m.CmdSlew(c.m.gains.slew_w, c.m.gains.slew_a);
        f.Skip(4);
    } else f.y += 30;

    if (ui.Section(f.x, f.y, f.w, "Sensors, recovery and momentum", &st.open[3])) {
        f.y += 30;
        uint8_t mask = have ? tm.sensor_mask : kEnAll;
        bool g = mask & kEnGyro, s_ = mask & kEnStarTracker, su = mask & kEnSun, mg = mask & kEnMag;
        float cw, x0 = f.x;
        bool ch = false;
        ch |= ui.Check(x0, f.y, "Gyro", &g, &cw); x0 += cw + 6;
        ch |= ui.Check(x0, f.y, "Star tracker", &s_, &cw); x0 += cw + 6;
        ch |= ui.Check(x0, f.y, "Sun", &su, &cw); x0 += cw + 6;
        ch |= ui.Check(x0, f.y, "Mag", &mg, &cw);
        if (ch) m.CmdSensorMask(static_cast<uint8_t>((g ? kEnGyro : 0) | (s_ ? kEnStarTracker : 0) | (su ? kEnSun : 0) | (mg ? kEnMag : 0)));
        f.y += 26;
        bool ar = have ? (tm.flags & kTfAutoRecover) : true;
        if (ui.Check(f.x, f.y, "Autonomous recovery from SAFE mode", &ar, &cw)) m.CmdAutoRecover(ar);
        f.y += 26;
        f.Label("Momentum dump (magnetorquers unload the wheels)");
        if (ui.Button(f.Third(0), "Auto", 0, true, "d0")) m.CmdMomDump(0);
        if (ui.Button(f.Third(1), "Force", 0, true, "d1")) m.CmdMomDump(1);
        if (ui.Button(f.Third(2), "Inhibit", 0, true, "d2")) m.CmdMomDump(2);
        f.y += kRow + 5;
        if (ui.Button(f.Half(0), "Clear faults", 0, true, "cf")) m.CmdClearFaults();
        if (ui.Button(f.Half(1), "Reset attitude filter", 0, true, "rf")) m.CmdResetFilter();
        f.y += kRow + 9;
    } else f.y += 30;

    if (ui.Section(f.x, f.y, f.w, "Uplink security (HMAC-SHA256 authenticated)", &st.open[4])) {
        f.y += 30;
        char b[160];
        std::snprintf(b, sizeof b, "accepted %u   auth failures %u   replays rejected %u   invalid %u", tm.cmd_ok, tm.cmd_auth_fail, tm.cmd_replay, tm.cmd_bad);
        f.y += ui.Para(f.x + 2, f.y, f.w - 4, b, P.text_muted, kSmall) + 4;
        if (ui.Button(f.Third(0), "Forged cmd", 2, true, "fg")) m.SendForged();
        if (ui.Button(f.Third(1), "Replay last", 2, true, "rp")) m.SendReplay();
        if (ui.Button(f.Third(2), "Tamper", 2, true, "tp")) m.SendTampered();
        f.y += kRow + 5;
        f.y += ui.Para(f.x + 2, f.y, f.w - 4, "Attack buttons send hostile frames; the spacecraft must refuse them.", P.text_faint, kSmall) + 4;
    } else f.y += 30;

    if (ui.Section(f.x, f.y, f.w, "Command history", &st.open[5])) {
        f.y += 30;
        int n = 0;
        for (auto it = m.gs.cmds.rbegin(); it != m.gs.cmds.rend() && n < 14; ++it, ++n) {
            Rect r{f.x, f.y, f.w, 20}; f.y += 21;
            char b[24]; std::snprintf(b, sizeof b, "#%u", it->counter);
            ui.Text(r.x + 2, r.y + 3, b, P.text_faint, kSmall, Face::Mono);
            ui.Text(r.x + 46, r.y + 3, ui.Fit(it->desc, r.w - 190), it->forged ? Rgb(0.85f, 0.5f, 0.95f) : P.text_primary, kSmall);
            const char* rn = it->result < 0 ? "pending" : ground::ResultName(it->result);
            UiColor col = it->result < 0 ? P.text_faint : (it->result == 0 ? P.success : P.danger);
            ui.Text(r.r() - 6 - ui.TextW(rn, kSmall, Face::Bold), r.y + 3, rn, col, kSmall, Face::Bold);
        }
        if (!n) { ui.Text(f.x + 2, f.y, "(no commands sent yet)", P.text_faint, kSmall); f.y += 20; }
    } else f.y += 30;
    EndScroll(c, f);
    ui.PopClip();
}

}  // namespace nt::studio
