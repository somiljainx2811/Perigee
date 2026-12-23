// orbit.h - orbital mechanics: classical elements, Kepler's equation, analytic Keplerian
// propagation (with secular J2 drift), geometry for ground stations and pass prediction.
// All double precision, SI units, ECI = true-of-date equatorial inertial frame.
#pragma once
#include <cmath>
#include <vector>

#include "core/ephemeris.h"
#include "core/mathx.h"

namespace sc::sim {

struct Elements {
    double a = 6.92e6, e = 0.001, i = 97.6 * kDeg2Rad, raan = 0, argp = 0, nu = 0;  // m, -, rad, rad, rad, rad
};
struct OrbitState { Vec3d r, v; };

inline double WrapPi(double x) { x = std::fmod(x + kPiT<double>, 2 * kPiT<double>); if (x < 0) x += 2 * kPiT<double>; return x - kPiT<double>; }
inline double Wrap2Pi(double x) { x = std::fmod(x, 2 * kPiT<double>); if (x < 0) x += 2 * kPiT<double>; return x; }

inline double SolveKepler(double M, double e) {
    M = WrapPi(M);
    double E = e < 0.8 ? M : kPiT<double>;
    for (int k = 0; k < 40; ++k) {
        double f = E - e * std::sin(E) - M, fp = 1 - e * std::cos(E);
        double d = f / fp;
        E -= d;
        if (std::fabs(d) < 1e-13) break;
    }
    return E;
}
inline double TrueToMean(double nu, double e) {
    double E = 2 * std::atan2(std::sqrt(1 - e) * std::sin(nu / 2), std::sqrt(1 + e) * std::cos(nu / 2));
    return E - e * std::sin(E);
}
inline double MeanToTrue(double M, double e) {
    double E = SolveKepler(M, e);
    return 2 * std::atan2(std::sqrt(1 + e) * std::sin(E / 2), std::sqrt(1 - e) * std::cos(E / 2));
}
inline double MeanMotion(double a) { return std::sqrt(kMuEarth / (a * a * a)); }
inline double Period(double a) { return 2 * kPiT<double> / MeanMotion(a); }

inline OrbitState ElementsToState(const Elements& el) {
    double p = el.a * (1 - el.e * el.e);
    double r = p / (1 + el.e * std::cos(el.nu));
    Vec3d rp(r * std::cos(el.nu), r * std::sin(el.nu), 0);
    double k = std::sqrt(kMuEarth / p);
    Vec3d vp(-k * std::sin(el.nu), k * (el.e + std::cos(el.nu)), 0);
    double co = std::cos(el.raan), so = std::sin(el.raan), ci = std::cos(el.i), si = std::sin(el.i), cw = std::cos(el.argp), sw = std::sin(el.argp);
    auto rot = [&](const Vec3d& u) {
        return Vec3d((co * cw - so * sw * ci) * u.x + (-co * sw - so * cw * ci) * u.y, (so * cw + co * sw * ci) * u.x + (-so * sw + co * cw * ci) * u.y,
                     (sw * si) * u.x + (cw * si) * u.y);
    };
    return {rot(rp), rot(vp)};
}

inline Elements StateToElements(const Vec3d& r, const Vec3d& v) {
    Elements el;
    double rn = Norm(r), vn2 = Dot(v, v);
    Vec3d h = Cross(r, v);
    double hn = Norm(h);
    Vec3d n(-h.y, h.x, 0);
    double nn = Norm(n);
    Vec3d ev = (r * (vn2 - kMuEarth / rn) - v * Dot(r, v)) / kMuEarth;
    el.e = Norm(ev);
    double energy = vn2 / 2 - kMuEarth / rn;
    el.a = -kMuEarth / (2 * energy);
    el.i = std::acos(Clamp(h.z / hn, -1.0, 1.0));
    el.raan = nn > 1e-9 ? Wrap2Pi(std::atan2(n.y, n.x)) : 0;
    if (el.e > 1e-9) {
        el.argp = nn > 1e-9 ? std::acos(Clamp(Dot(n, ev) / (nn * el.e), -1.0, 1.0)) : std::atan2(ev.y, ev.x);
        if (ev.z < 0 && nn > 1e-9) el.argp = 2 * kPiT<double> - el.argp;
        el.nu = std::acos(Clamp(Dot(ev, r) / (el.e * rn), -1.0, 1.0));
        if (Dot(r, v) < 0) el.nu = 2 * kPiT<double> - el.nu;
    } else {  // near-circular: measure from the ascending node
        el.argp = 0;
        el.nu = nn > 1e-9 ? std::acos(Clamp(Dot(n, r) / (nn * rn), -1.0, 1.0)) : std::atan2(r.y, r.x);
        if (nn > 1e-9 && r.z < 0) el.nu = 2 * kPiT<double> - el.nu;
    }
    return el;
}

// Keplerian propagation with the secular effect of J2 on RAAN, argument of perigee and mean anomaly.
inline Elements PropagateElements(const Elements& el, double dt, bool j2 = true) {
    Elements o = el;
    double n = MeanMotion(el.a), p = el.a * (1 - el.e * el.e);
    double M = TrueToMean(el.nu, el.e);
    double dM = n;
    if (j2) {
        double k = 1.5 * kJ2 * (kRadiusEarth / p) * (kRadiusEarth / p) * n, ci = std::cos(el.i);
        o.raan = Wrap2Pi(el.raan - k * ci * dt);
        o.argp = Wrap2Pi(el.argp + 0.5 * k * (5 * ci * ci - 1) * dt);
        dM += 0.5 * k * std::sqrt(1 - el.e * el.e) * (3 * ci * ci - 1);
    }
    o.nu = Wrap2Pi(MeanToTrue(M + dM * dt, el.e));
    return o;
}
inline OrbitState KeplerPropagate(const OrbitState& s, double dt, bool j2 = true) {
    return ElementsToState(PropagateElements(StateToElements(s.r, s.v), dt, j2));
}

// ---------------------------------------------------------------- ground stations & passes
struct GroundSite {
    const char* name = "";
    double lat_deg = 0, lon_deg = 0, alt_m = 0;
    double min_el_deg = 5;
};
struct LookAngles { double az = 0, el = 0, range = 0; };
inline LookAngles Look(const GroundSite& g, const Vec3d& r_eci, double gmst) {
    Vec3d sat = EciToEcef(r_eci, gmst);
    double lat = g.lat_deg * kDeg2Rad, lon = g.lon_deg * kDeg2Rad;
    Vec3d d = sat - GeodeticToEcef(lat, lon, g.alt_m);
    double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    double e = -so * d.x + co * d.y, n = -sl * co * d.x - sl * so * d.y + cl * d.z, u = cl * co * d.x + cl * so * d.y + sl * d.z;
    double range = Norm(d);
    return {Wrap2Pi(std::atan2(e, n)), std::asin(Clamp(u / range, -1.0, 1.0)), range};
}
struct Pass { double aos = 0, los = 0, max_el = 0, t_max = 0; };  // seconds from now

inline std::vector<Pass> PredictPasses(const OrbitState& now, double jd_now, const GroundSite& site, double horizon_s, double step_s = 20.0) {
    std::vector<Pass> out;
    Elements el0 = StateToElements(now.r, now.v);
    bool in = false;
    Pass cur;
    double min_el = site.min_el_deg * kDeg2Rad;
    for (double t = 0; t <= horizon_s; t += step_s) {
        Elements el = PropagateElements(el0, t);
        OrbitState s = ElementsToState(el);
        LookAngles la = Look(site, s.r, Gmst(jd_now + t / 86400.0));
        if (la.el > min_el) {
            if (!in) { in = true; cur = Pass(); cur.aos = t; cur.max_el = la.el; cur.t_max = t; }
            if (la.el > cur.max_el) { cur.max_el = la.el; cur.t_max = t; }
            cur.los = t;
        } else if (in) { in = false; out.push_back(cur); }
    }
    if (in) out.push_back(cur);
    return out;
}

}  // namespace sc::sim
