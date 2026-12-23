// Telemetry graph, ground track map and timeline editors.
#include <algorithm>

#include "sim/orbit.h"
#include "studio/editor.h"

namespace nt::studio {
using namespace sc;

namespace {
double NiceStep(double range, int target) {
    double raw = range / std::max(1, target);
    double p = std::pow(10.0, std::floor(std::log10(std::max(raw, 1e-12))));
    double f = raw / p;
    double n = f < 1.5 ? 1 : (f < 3.5 ? 2 : (f < 7.5 ? 5 : 10));
    return n * p;
}
std::string Num(double v, double step) {
    char b[32];
    int dec = step >= 1 ? 0 : std::min(5, static_cast<int>(std::ceil(-std::log10(step))));
    std::snprintf(b, sizeof b, "%.*f", dec, v);
    if (std::atof(b) == 0.0) std::snprintf(b, sizeof b, "%.*f", dec, 0.0);   // never print "-0.00"
    return b;
}
// first index with T >= t (ring is ordered by time)
size_t LowerBound(const ground::Ring& r, float t) {
    size_t lo = 0, hi = r.size();
    while (lo < hi) { size_t mid = (lo + hi) / 2; if (r.T(mid) < t) lo = mid + 1; else hi = mid; }
    return lo;
}
}  // namespace

// ------------------------------------------------------------------------------------ Graph
void DrawGraph(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    Mission& m = c.m;
    st.channels.erase(std::remove_if(st.channels.begin(), st.channels.end(), [](int ch) { return ch < 0 || ch >= ground::C_COUNT; }), st.channels.end());
    if (st.channels.empty()) st.channels = {ground::C_ATT_ERR, ground::C_EST_ERR};
    // toolbar
    Flow fl({c.body.x + 6, c.body.y + 4, c.body.w - 12, 24});
    if (ui.Button(fl.Next(100), st.picker_open ? "Channels  x" : "Channels...", st.picker_open ? 4 : 0, true, "pk")) st.picker_open = !st.picker_open;
    static const std::vector<std::string> wins = {"30 s", "2 min", "5 min", "10 min", "30 min", "50 min"};
    static const float wv[] = {30, 120, 300, 600, 1800, 3000};
    int wi = 1; for (int i = 0; i < 6; ++i) if (std::fabs(wv[i] - st.window) < 1) wi = i;
    int nwi = ui.Dropdown(fl.Next(84), wins, wi, "win");
    if (nwi != wi) st.window = wv[nwi];
    if (ui.Button(fl.Next(62), st.paused ? "Resume" : "Pause", st.paused ? 4 : 0, true, "ps")) { st.paused = !st.paused; st.frozen_t = static_cast<float>(m.time()); }
    ui.Toggle(fl.Next(78), "Auto Y", &st.autoscale, "ay");
    if (!st.autoscale) {
        double lo = st.ymin, hi = st.ymax;
        if (ui.Drag(fl.Next(90), "min", &lo, -1e6, 1e6, 0.05, "%.2f")) st.ymin = static_cast<float>(lo);
        if (ui.Drag(fl.Next(90), "max", &hi, -1e6, 1e6, 0.05, "%.2f")) st.ymax = static_cast<float>(hi);
    }
    // legend: its own wrapped rows above the plot (never drawn over the curves)
    Flow lg({c.body.x + 8, fl.Bottom() + 6, c.body.w - 16, 16}, 16, 10);
    {
        int k = 0;
        for (int ch : st.channels) {
            const auto& info = ground::ChannelInfo(ch);
            std::string label = std::string(info.name) + (info.unit[0] ? std::string(" [") + info.unit + "]" : "");
            std::string shown = ui.Fit(label, std::max(60.0f, lg.w));
            Rect r = lg.Next(ui.TextW(shown, kSmall) + 20);
            auto cc = ground::ChannelColor(k++);
            ui.Fill({r.x, r.y + 6, 12, 3}, Rgb(cc.r, cc.g, cc.b), 1);
            ui.Text(r.x + 17, r.y, shown, P.text_primary, kSmall);
        }
    }
    Rect plot{c.body.x + 6, lg.Bottom() + 6, c.body.w - 12, c.body.b() - lg.Bottom() - 12};
    if (plot.h < 60) return;
    Rect inner{plot.x + 52, plot.y + 4, plot.w - 60, plot.h - 22};
    ui.Fill(plot, P.bg, 5);
    if (inner.w < 40 || inner.h < 30) return;
    double now = st.paused ? st.frozen_t : m.time();
    double t1 = now, t0 = std::max(0.0, now - st.window);
    const double win = std::max(5.0, t1 - t0);
    // data bounds
    double ymin = 1e30, ymax = -1e30;
    for (int ch : st.channels) {
        const auto& r = m.gs.ch[ch];
        for (size_t i = LowerBound(r, static_cast<float>(t0)); i < r.size(); ++i) { if (r.T(i) > t1) break; double v = r.V(i); ymin = std::min(ymin, v); ymax = std::max(ymax, v); }
    }
    if (ymin > ymax) { ymin = -1; ymax = 1; }
    if (!st.autoscale) { ymin = st.ymin; ymax = st.ymax; if (ymax <= ymin) ymax = ymin + 1; }
    else {
        if (st.fill_zero && ymin > 0 && ymin < (ymax - ymin) * 1.5) ymin = 0;
        double pad = (ymax - ymin) * 0.08; if (pad < 1e-9) pad = std::max(0.01, std::fabs(ymax) * 0.1);
        ymin -= pad; ymax += pad;
        st.ymin = static_cast<float>(ymin); st.ymax = static_cast<float>(ymax);
    }
    // grid
    double ys = NiceStep(ymax - ymin, std::max(2, static_cast<int>(inner.h / 38)));
    ui.PushClip(plot);
    for (double v = std::ceil(ymin / ys) * ys; v <= ymax; v += ys) {
        float y = inner.b() - static_cast<float>((v - ymin) / (ymax - ymin)) * inner.h;
        ui.HLine(inner.x, y, inner.w, A(P.border, std::fabs(v) < ys * 0.01 ? 0.9f : 0.4f));
        ui.Text(plot.x + 4, y - 7, Num(v, ys), P.text_muted, kSmall, Face::Mono);
    }
    double xs = NiceStep(win, std::max(2, static_cast<int>(inner.w / 90)));
    for (double t = std::ceil(t0 / xs) * xs; t <= t1; t += xs) {
        float xx = inner.x + static_cast<float>((t - t0) / win) * inner.w;
        ui.VLine(xx, inner.y, inner.h, A(P.border, 0.3f));
        char b[24]; std::snprintf(b, sizeof b, "%.0f s", t);
        ui.Text(xx - 14, inner.b() + 4, b, P.text_faint, kSmall, Face::Mono);
    }
    // curves
    ui.PushClip(inner);
    int ci = 0;
    std::vector<std::pair<float, float>> pts;
    const int cols = std::max(1, static_cast<int>(inner.w));
    std::vector<float> mn(cols), mx(cols), first(cols);
    std::vector<char> has(cols);
    for (int ch : st.channels) {
        UiColor col = [&] { auto cc = ground::ChannelColor(ci++); return Rgb(cc.r, cc.g, cc.b); }();
        const auto& r = m.gs.ch[ch];
        std::fill(has.begin(), has.end(), 0);
        size_t i0 = LowerBound(r, static_cast<float>(t0));
        if (i0 > 0) --i0;
        for (size_t i = i0; i < r.size(); ++i) {
            double t = r.T(i);
            if (t > t1) break;
            int cx = std::clamp(static_cast<int>((t - t0) / win * cols), 0, cols - 1);
            float v = r.V(i);
            if (!has[cx]) { has[cx] = 1; mn[cx] = mx[cx] = first[cx] = v; } else { mn[cx] = std::min(mn[cx], v); mx[cx] = std::max(mx[cx], v); }
        }
        pts.clear();
        float last_v = 0; bool have_last = false;
        for (int k = 0; k < cols; ++k) {
            if (!has[k]) continue;
            float xx = inner.x + (k + 0.5f) * inner.w / cols;
            float a = mn[k], b = mx[k];
            if (have_last && std::fabs(last_v - a) > std::fabs(last_v - b)) std::swap(a, b);   // keep the path continuous
            pts.push_back({xx, a});
            if (b != a) pts.push_back({xx, b});
            last_v = b; have_last = true;
        }
        auto Y = [&](float v) { return inner.b() - static_cast<float>((v - ymin) / (ymax - ymin)) * inner.h; };
        for (size_t k = 1; k < pts.size(); ++k) {
            if (pts[k].first - pts[k - 1].first > 60) continue;   // data gap (reset / paused sim)
            ui.r->DrawLine(pts[k - 1].first, Y(pts[k - 1].second), pts[k].first, Y(pts[k].second), 1.5f, col);
        }
    }
    // hover cursor
    if (ui.Hovering(inner)) {
        float mx = ui.in.mouse_x;
        double t = t0 + (mx - inner.x) / inner.w * win;
        ui.VLine(mx, inner.y, inner.h, A(P.text_primary, 0.5f));
        float ty = ui.in.mouse_y + 14;
        float tw = 150;
        float th = 20 + st.channels.size() * 16;
        float tx = mx + 14 + tw > inner.r() ? mx - 14 - tw : mx + 14;
        if (ty + th > inner.b()) ty = inner.b() - th;
        ui.Fill({tx, ty, tw, th}, A(P.surface, 0.96f), 5);
        ui.Stroke({tx, ty, tw, th}, P.border, 5);
        char b[32]; std::snprintf(b, sizeof b, "t = %.1f s", t);
        ui.Text(tx + 8, ty + 4, b, P.text_muted, kSmall, Face::Mono);
        int k = 0;
        for (int ch : st.channels) {
            const auto& r = m.gs.ch[ch];
            size_t i = LowerBound(r, static_cast<float>(t));
            auto cc = ground::ChannelColor(k);
            float yy = ty + 20 + k * 16;
            ui.Fill({tx + 8, yy + 5, 8, 3}, Rgb(cc.r, cc.g, cc.b), 1);
            if (i < r.size()) { char vb[32]; std::snprintf(vb, sizeof vb, "%.4g", r.V(i)); ui.Text(tx + 22, yy, vb, P.text_primary, kSmall, Face::Mono); }
            ++k;
        }
    }
    ui.PopClip();
    ui.PopClip();
    // channel picker overlay (right side)
    if (st.picker_open) {
        Rect pk{plot.r() - 250, plot.y + 4, 244, plot.h - 8};
        ui.r->DrawShadow(pk.x, pk.y, pk.w, pk.h, 6, 16, 0, 4, A(P.shadow, 0.6f));
        ui.Fill(pk, P.surface, 6); ui.Stroke(pk, P.border, 6);
        float total = 0;
        { const char* g = ""; for (int ch = 0; ch < ground::C_COUNT; ++ch) { if (std::string(ground::ChannelInfo(ch).group) != g) { g = ground::ChannelInfo(ch).group; total += 22; } total += 21; } }
        ui.Scroll(pk, total + 8, &st.pick_scroll);
        ui.PushClip(pk);
        float y = pk.y + 6 - st.pick_scroll;
        std::string g = "";
        for (int ch = 0; ch < ground::C_COUNT; ++ch) {
            const auto& info = ground::ChannelInfo(ch);
            if (g != info.group) { g = info.group; ui.Text(pk.x + 10, y + 4, g, P.accent_text, kSmall, Face::Bold); y += 22; }
            bool on = std::find(st.channels.begin(), st.channels.end(), ch) != st.channels.end();
            bool was = on;
            float cw;
            ui.PushId(static_cast<uint32_t>(ch + 1));
            ui.Check(pk.x + 10, y, ui.Fit(info.name, 180), &on, &cw);
            ui.PopId();
            ui.Text(pk.r() - 12 - ui.TextW(info.unit, kSmall), y + 3, info.unit, P.text_faint, kSmall);
            if (on != was) {
                if (on) { if (st.channels.size() < 8) st.channels.push_back(ch); }
                else if (st.channels.size() > 1) st.channels.erase(std::find(st.channels.begin(), st.channels.end(), ch));
            }
            y += 21;
        }
        ui.PopClip();
    }
}

// ------------------------------------------------------------------------------------ Ground track
void DrawGroundTrack(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    Mission& m = c.m;
    Flow fl({c.body.x + 6, c.body.y + 4, c.body.w - 12, 22});
    auto chk = [&](const char* label, bool* v) { Rect r = fl.Next(ui.CheckW(label) + 6, 22); ui.Check(r.x, r.y + 1, label, v, nullptr); };
    chk("Predicted track", &st.show_orbit); chk("Footprint", &st.show_vectors); chk("Stations", &st.show_gs); chk("Night", &st.show_grid);
    // fit 2:1 map
    Rect area{c.body.x + 6, fl.Bottom() + 6, c.body.w - 12, c.body.b() - fl.Bottom() - 12};
    if (area.w < 40 || area.h < 30) return;
    float mw = std::min(area.w, area.h * 2), mh = mw / 2;
    Rect map{area.cx() - mw / 2, area.cy() - mh / 2, mw, mh};
    ui.Fill(area, P.bg, 5);
    ui.PushClip(area);
    if (c.sh.earth_img >= 0) ui.r->DrawImage(c.sh.earth_img, map.x, map.y, map.w, map.h, Rgb(0.85f, 0.88f, 0.95f, 1));
    auto PX = [&](double lon_deg) { return map.x + static_cast<float>((lon_deg + 180.0) / 360.0) * map.w; };
    auto PY = [&](double lat_deg) { return map.y + static_cast<float>((90.0 - lat_deg) / 180.0) * map.h; };
    const sim::Truth& tr = m.world.truth;
    // night shading
    Vec3d sun = tr.sun_eci;
    Vec3d sun_e = EciToEcef(sun, tr.gmst);
    double s_lat = std::asin(sun_e.z), s_lon = std::atan2(sun_e.y, sun_e.x);
    if (st.show_grid) {
        for (int lon = -180; lon < 180; lon += 3) {
            double dl = (lon + 1.5) * kDeg2Rad - s_lon;
            double tl = std::tan(s_lat);
            double lat_t = std::fabs(tl) < 1e-6 ? 0 : std::atan(-std::cos(dl) / tl);
            double lat_edge = s_lat >= 0 ? -90 : 90;   // the night side lies towards the pole opposite to the sub-solar latitude
            double y0 = PY(lat_t * kRad2Deg), y1 = PY(lat_edge);
            ui.Fill({PX(lon), static_cast<float>(std::min(y0, y1)), map.w * 3.0f / 360.0f + 0.6f, std::fabs(static_cast<float>(y1 - y0))}, Rgb(0.0f, 0.0f, 0.06f, 0.5f));
        }
    }
    // graticule
    for (int lon = -180; lon <= 180; lon += 30) { ui.VLine(PX(lon), map.y, map.h, A(Rgb(1, 1, 1), lon == 0 ? 0.28f : 0.12f)); if (lon > -180 && lon < 180) ui.Text(PX(lon) + 2, map.b() - 14, std::to_string(lon), A(Rgb(1, 1, 1), 0.6f), kSmall); }
    for (int lat = -60; lat <= 60; lat += 30) { ui.HLine(map.x, PY(lat), map.w, A(Rgb(1, 1, 1), lat == 0 ? 0.28f : 0.12f)); ui.Text(map.x + 3, PY(lat) - 13, std::to_string(lat), A(Rgb(1, 1, 1), 0.6f), kSmall); }
    // past track from the decimated trail
    auto geo = [&](const Vec3d& r_eci, double jd) { Geodetic g = EcefToGeodetic(EciToEcef(r_eci, Gmst(jd))); return std::make_pair(g.lat * kRad2Deg, g.lon * kRad2Deg); };
    auto polyline = [&](const std::vector<std::pair<double, double>>& p, UiColor col, float width, bool dashed) {
        for (size_t i = 1; i < p.size(); ++i) {
            if (std::fabs(p[i].second - p[i - 1].second) > 180) continue;   // dateline wrap
            if (dashed && (i / 2) % 2) continue;
            ui.r->DrawLine(PX(p[i - 1].second), PY(p[i - 1].first), PX(p[i].second), PY(p[i].first), width, col);
        }
    };
    std::vector<std::pair<double, double>> past;
    for (auto& tp : c.sh.trail) past.push_back(geo(tp.r, tp.jd));
    past.push_back(geo(tr.r, tr.jd));
    polyline(past, Rgb(1.0f, 0.85f, 0.3f, 0.95f), 2.0f, false);
    if (st.show_orbit) {
        std::vector<std::pair<double, double>> fut;
        sim::Elements el0 = sim::StateToElements(tr.r, tr.v);
        double T = sim::Period(el0.a);
        for (double t = 0; t <= T * 1.05; t += 20) { sim::OrbitState s = sim::ElementsToState(sim::PropagateElements(el0, t)); fut.push_back(geo(s.r, tr.jd + t / 86400.0)); }
        polyline(fut, Rgb(0.55f, 0.85f, 1.0f, 0.8f), 1.5f, true);
    }
    // footprint (visibility circle)
    auto sub = geo(tr.r, tr.jd);
    if (st.show_vectors) {
        double h = Norm(tr.r) - kRadiusEarth;
        double ang = std::acos(kRadiusEarth / (kRadiusEarth + h));
        double lat0 = sub.first * kDeg2Rad, lon0 = sub.second * kDeg2Rad;
        std::vector<std::pair<double, double>> ring;
        for (int i = 0; i <= 72; ++i) {
            double b = i * 5.0 * kDeg2Rad;
            double lat = std::asin(std::sin(lat0) * std::cos(ang) + std::cos(lat0) * std::sin(ang) * std::cos(b));
            double lon = lon0 + std::atan2(std::sin(b) * std::sin(ang) * std::cos(lat0), std::cos(ang) - std::sin(lat0) * std::sin(lat));
            ring.push_back({lat * kRad2Deg, std::fmod(lon * kRad2Deg + 540.0, 360.0) - 180.0});
        }
        polyline(ring, Rgb(1, 1, 1, 0.55f), 1.2f, false);
    }
    // stations
    if (st.show_gs) {
        for (auto& s : kSites) {
            sim::GroundSite gsite{s.name, s.lat, s.lon, s.alt, 5};
            sim::LookAngles la = sim::Look(gsite, tr.r, tr.gmst);
            bool vis = la.el > 5 * kDeg2Rad;
            float px = PX(s.lon), py = PY(s.lat);
            UiColor col = vis ? P.success : Rgb(0.95f, 0.95f, 1.0f, 0.85f);
            if (vis) ui.r->DrawLine(px, py, PX(sub.second), PY(sub.first), 1.2f, A(P.success, 0.7f));
            ui.r->DrawTriangle(px, py - 5, px - 4.5f, py + 3.5f, px + 4.5f, py + 3.5f, col);
            ui.Text(px + 7, py - 7, s.name, col, kSmall);
        }
    }
    // spacecraft marker
    {
        float px = PX(sub.second), py = PY(sub.first);
        ui.r->DrawCircle(px, py, 9, A(P.warning, 0.25f));
        ui.r->DrawCircle(px, py, 4.5f, Rgb(1.0f, 0.82f, 0.25f));
        ui.r->DrawCircle(px, py, 2, Rgb(0.1f, 0.1f, 0.1f));
        char b[96]; std::snprintf(b, sizeof b, "%.1f, %.1f   alt %.0f km   %s", sub.first, sub.second, (Norm(tr.r) - kRadiusEarth) / 1e3, tr.eclipse ? "eclipse" : "sunlit");
        std::string hud = ui.Fit(b, std::max(40.0f, map.w - 20), kSmall);
        ui.Fill({map.x + 4, map.y + 3, ui.TextW(hud, kSmall, Face::Mono) + 10, 17}, Rgb(0, 0, 0, 0.6f), 4);
        ui.Text(map.x + 9, map.y + 6, hud, Rgb(1, 1, 1, 0.95f), kSmall, Face::Mono);
    }
    // sun marker
    ui.r->DrawCircle(PX(s_lon * kRad2Deg), PY(s_lat * kRad2Deg), 5, Rgb(1.0f, 0.9f, 0.3f));
    if (ui.Hovering(map)) {
        double lon = (ui.in.mouse_x - map.x) / map.w * 360.0 - 180.0, lat = 90.0 - (ui.in.mouse_y - map.y) / map.h * 180.0;
        char b[48]; std::snprintf(b, sizeof b, "%.1f, %.1f", lat, lon);
        float cw = ui.TextW(b, kSmall, Face::Mono);
        ui.Fill({map.r() - cw - 14, map.b() - 22, cw + 10, 17}, Rgb(0, 0, 0, 0.6f), 4);   // bottom-right: clear of the sat readout
        ui.Text(map.r() - 9 - cw, map.b() - 19, b, Rgb(1, 1, 1, 0.95f), kSmall, Face::Mono);
    }
    ui.PopClip();
}

// ------------------------------------------------------------------------------------ Timeline
void DrawTimeline(EditorCtx& c) {
    Ui& ui = c.ui; const auto& P = *ui.P; AreaState& st = c.st;
    Mission& m = c.m;
    // transport (wraps in narrow areas)
    Flow fl({c.body.x + 8, c.body.y + 6, c.body.w - 16, 26}, 26, 6);
    if (ui.Button(fl.Next(64), m.running ? "Pause" : "Run", m.running ? 0 : 1, true, "pp")) m.running = !m.running;
    if (ui.Button(fl.Next(60), "+10 s", 0, true, "s10")) { bool r = m.running; m.running = true; m.RunFor(10); m.running = r; }
    if (ui.Button(fl.Next(60), "+60 s", 0, true, "s60")) { bool r = m.running; m.running = true; m.RunFor(60); m.running = r; }
    if (ui.Button(fl.Next(60), "Reset", 0, true, "rs")) { m.Reset(); m.running = false; c.sh.trail.clear(); }
    double spd = m.speed;
    if (ui.Drag(fl.Next(140), "Speed", &spd, 0.1, 500, 0.5, "%.1f", "x")) m.speed = spd;
    const sim::Truth& tr = m.world.truth;
    sim::Elements el = sim::StateToElements(tr.r, tr.v);
    double period = sim::Period(el.a);
    char b[160];
    std::snprintf(b, sizeof b, "T+ %s   orbit %d   period %.1f min   %s", FormatDuration(m.time()).c_str(), static_cast<int>(m.time() / period) + 1, period / 60, FormatUtc(tr.jd).c_str());
    static const std::vector<std::string> wn = {"10 min", "30 min", "50 min"};
    static const double wvv[] = {600, 1800, 3000};
    double win = st.window < 100 ? 1800 : st.window;
    int wi = 1; for (int i = 0; i < 3; ++i) if (std::fabs(wvv[i] - win) < 1) wi = i;
    { int nw = ui.Dropdown(fl.Next(86), wn, wi, "tw"); st.window = static_cast<float>(wvv[nw]); win = wvv[nw]; }
    { Rect r = fl.Next(ui.TextW(b, kSmall, Face::Mono) + 4); ui.Text(r.x, r.y + 6, b, P.text_muted, kSmall, Face::Mono); }
    // lanes
    Rect lanes{c.body.x + 8, fl.Bottom() + 10, c.body.w - 16, c.body.b() - fl.Bottom() - 14};
    if (lanes.h < 40 || lanes.w < 120) return;
    float lh = std::clamp((lanes.h - 22) / 4.0f, 10.0f, 22.0f);
    double now = m.time();
    float lx = lanes.x + 66, lw = lanes.w - 74;
    double t0 = now - win;
    const char* names[4] = {"Mode", "Eclipse", "Faults", "Pointing"};
    for (int i = 0; i < 4; ++i) { ui.Text(lanes.x, lanes.y + i * (lh + 4) + 3, names[i], P.text_muted, kSmall); ui.Fill({lx, lanes.y + i * (lh + 4), lw, lh}, P.surface_alt, 3); }
    auto lane = [&](int idx, int chan, auto colorize) {
        const auto& r = m.gs.ch[chan];
        float y = lanes.y + idx * (lh + 4);
        bool in_run = false; double run_t = 0; UiColor run_col;
        auto X = [&](double t) { return lx + static_cast<float>(std::clamp((t - t0) / win, 0.0, 1.0)) * lw; };
        auto flush = [&](double t_end) {
            if (!in_run) return;
            float xa = X(run_t), xb = X(t_end);
            if (xb - xa > 0.2f) ui.Fill({xa, y, xb - xa + 0.5f, lh}, run_col, 0);
        };
        for (size_t i = LowerBound(r, static_cast<float>(std::max(0.0, t0))); i < r.size(); ++i) {
            double ta = r.T(i);
            if (ta > now) break;
            UiColor col = colorize(r.V(i));
            if (!in_run) { in_run = true; run_t = ta; run_col = col; }
            else if (col.r != run_col.r || col.g != run_col.g || col.b != run_col.b || col.a != run_col.a) { flush(ta); run_t = ta; run_col = col; }
        }
        flush(now);
    };
    lane(0, ground::C_MODE, [&](float v) { return ModeColor(static_cast<int>(v + 0.5f)); });
    lane(1, ground::C_ECLIPSE, [&](float v) { return v > 0.5f ? Rgb(0.25f, 0.28f, 0.5f) : Rgb(0.95f, 0.8f, 0.3f, 0.35f); });
    lane(2, ground::C_NFAULT, [&](float v) { return v > 0.5f ? A(P.danger, 0.9f) : A(P.success, 0.25f); });
    lane(3, ground::C_ATT_ERR, [&](float v) { return v < 0.3f ? A(P.success, 0.5f) : (v < 2 ? A(P.warning, 0.8f) : A(P.danger, 0.9f)); });
    // plan markers
    for (auto& it : m.gs.plan) { if (it.t >= t0 && it.t <= now + win * 0.0) ui.Fill({lx + static_cast<float>((it.t - t0) / win) * lw - 1, lanes.y - 4, 2, lanes.h}, A(P.accent_text, 0.8f)); }
    // axis
    double xs = NiceStep(win, 6);
    for (double t = std::max(0.0, std::ceil(t0 / xs) * xs); t <= now; t += xs) {
        float xx = lx + static_cast<float>((t - t0) / win) * lw;
        ui.VLine(xx, lanes.y, 4 * (lh + 4) - 4, A(P.border, 0.25f));
        ui.Text(xx - 14, lanes.y + 4 * (lh + 4), FormatDuration(t), P.text_faint, kSmall, Face::Mono);
    }
    if (ui.Hovering({lx, lanes.y, lw, 4 * (lh + 4)})) {
        double t = t0 + (ui.in.mouse_x - lx) / lw * win;
        ui.VLine(ui.in.mouse_x, lanes.y, 4 * (lh + 4) - 4, A(P.text_primary, 0.6f));
        const auto& r = m.gs.ch[ground::C_MODE];
        size_t i = LowerBound(r, static_cast<float>(t));
        if (i < r.size()) { std::string s = std::string("t=") + FormatDuration(t) + "  " + ground::ModeName(static_cast<int>(r.V(i) + 0.5f)); ui.Text(std::min(ui.in.mouse_x + 8, lanes.r() - ui.TextW(s, kSmall) - 4), lanes.y - 2, s, P.text_primary, kSmall, Face::Mono); }
    }
}

}  // namespace nt::studio
