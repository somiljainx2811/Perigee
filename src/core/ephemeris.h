// ephemeris.h - time, Sun direction and Earth magnetic-field models. Shared by the simulator
// ("truth" environment) and the flight software (onboard reference models). The flight computer
// uses the *simple* dipole, while the simulator's truth field is perturbed, so the filter has
// to tolerate realistic model error.
#pragma once
#include <cmath>

#include "core/mathx.h"

namespace sc {

constexpr double kMuEarth = 3.986004418e14;    // m^3/s^2
constexpr double kRadiusEarth = 6378137.0;     // m (equatorial)
constexpr double kJ2 = 1.08262668e-3;
constexpr double kEarthRate = 7.2921150e-5;    // rad/s
constexpr double kJdJ2000 = 2451545.0;

inline double JulianDate(int y, int mo, int d, int h = 0, int mi = 0, double s = 0) {
    if (mo <= 2) { y -= 1; mo += 12; }
    int a = y / 100, b = 2 - a + a / 4;
    return std::floor(365.25 * (y + 4716)) + std::floor(30.6001 * (mo + 1)) + d + b - 1524.5 + (h + mi / 60.0 + s / 3600.0) / 24.0;
}
// Greenwich mean sidereal time, radians in [0, 2 pi).
inline double Gmst(double jd) {
    double d = jd - kJdJ2000;
    double deg = std::fmod(280.46061837 + 360.98564736629 * d, 360.0);
    if (deg < 0) deg += 360.0;
    return deg * kDeg2Rad;
}
// Inertial -> Earth-fixed rotation about Z by GMST.
inline Vec3d EciToEcef(const Vec3d& v, double gmst) {
    double c = std::cos(gmst), s = std::sin(gmst);
    return {c * v.x + s * v.y, -s * v.x + c * v.y, v.z};
}
inline Vec3d EcefToEci(const Vec3d& v, double gmst) {
    double c = std::cos(gmst), s = std::sin(gmst);
    return {c * v.x - s * v.y, s * v.x + c * v.y, v.z};
}
// Low-precision solar ephemeris (Astronomical Almanac, ~0.01 deg): unit vector Earth -> Sun in ECI.
inline Vec3d SunDirectionEci(double jd) {
    double n = jd - kJdJ2000;
    double L = std::fmod(280.460 + 0.9856474 * n, 360.0) * kDeg2Rad;
    double g = std::fmod(357.528 + 0.9856003 * n, 360.0) * kDeg2Rad;
    double lam = L + (1.915 * std::sin(g) + 0.020 * std::sin(2 * g)) * kDeg2Rad;
    double eps = (23.439 - 0.0000004 * n) * kDeg2Rad;
    return {std::cos(lam), std::cos(eps) * std::sin(lam), std::sin(eps) * std::sin(lam)};
}
// Cylindrical Earth shadow. True when the spacecraft is in umbra.
inline bool InEclipse(const Vec3d& r_eci, const Vec3d& sun_dir) {
    double along = Dot(r_eci, sun_dir);
    if (along > 0) return false;
    Vec3d perp = r_eci - sun_dir * along;
    return Norm(perp) < kRadiusEarth;
}

// Two-body + J2 gravitational acceleration (m/s^2) at ECI position r.
inline Vec3d GravityAccel(const Vec3d& r, bool j2 = true) {
    double rn = std::sqrt(Dot(r, r)), r2 = rn * rn;
    double k = -kMuEarth / (r2 * rn);
    if (!j2) return r * k;
    double c = 1.5 * kJ2 * (kRadiusEarth * kRadiusEarth) / r2;
    double z2 = r.z * r.z / r2;
    return {r.x * k * (1 + c * (1 - 5 * z2)), r.y * k * (1 + c * (1 - 5 * z2)), r.z * k * (1 + c * (3 - 5 * z2))};
}

struct Geodetic { double lat = 0, lon = 0, alt = 0; };  // rad, rad, m
inline Geodetic EcefToGeodetic(const Vec3d& p) {
    const double a = kRadiusEarth, f = 1.0 / 298.257223563, e2 = f * (2 - f);
    double lon = std::atan2(p.y, p.x), rho = std::sqrt(p.x * p.x + p.y * p.y);
    double lat = std::atan2(p.z, rho * (1 - e2));
    double N = a, h = 0;
    for (int i = 0; i < 6; ++i) {
        double s = std::sin(lat);
        N = a / std::sqrt(1 - e2 * s * s);
        h = rho / std::cos(lat) - N;
        lat = std::atan2(p.z, rho * (1 - e2 * N / (N + h)));
    }
    return {lat, lon, h};
}
inline Vec3d GeodeticToEcef(double lat, double lon, double alt) {
    const double a = kRadiusEarth, f = 1.0 / 298.257223563, e2 = f * (2 - f);
    double s = std::sin(lat), c = std::cos(lat);
    double N = a / std::sqrt(1 - e2 * s * s);
    return {(N + alt) * c * std::cos(lon), (N + alt) * c * std::sin(lon), (N * (1 - e2) + alt) * s};
}

// Centred-dipole geomagnetic field. `axis_ecef` is the dipole moment direction in the Earth frame.
struct DipoleModel {
    double b0 = 3.12e-5;  // T at the equator on the surface
    Vec3d axis_ecef;      // unit vector
    DipoleModel() {
        // Geomagnetic north pole near 80.4N 72.6W; the dipole moment points to the opposite hemisphere.
        double lat = 80.4 * kDeg2Rad, lon = -72.6 * kDeg2Rad;
        axis_ecef = Vec3d(-std::cos(lat) * std::cos(lon), -std::cos(lat) * std::sin(lon), -std::sin(lat));
    }
    Vec3d FieldEci(const Vec3d& r_eci, double gmst) const {
        Vec3d m = EcefToEci(axis_ecef, gmst);
        double r = Norm(r_eci);
        Vec3d rh = r_eci / r;
        double k = b0 * std::pow(kRadiusEarth / r, 3.0);
        return (rh * (3.0 * Dot(m, rh)) - m) * k;  // tesla
    }
};

}  // namespace sc
