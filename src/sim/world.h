// world.h - the simulated spacecraft and its environment ("truth"), the virtual sensor suite and
// the fault-injection catalogue.
//
//   state   : orbit (r, v), attitude q (body->inertial), body rate w, wheel speeds, wheel motor torque
//   forces  : two-body + J2 gravity
//   torques : gravity gradient, magnetorquers, residual dipole, aerodynamic, wheel reaction, injected
//   wheels  : first-order motor lag, torque/speed limits with back-EMF, viscous + Coulomb friction
//   sensors : gyro (ARW + bias random walk + scale), star tracker (keep-out cones, rate limit),
//             coarse sun sensor, magnetometer (bias + noise), GPS, wheel tachometers
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

#include "core/ephemeris.h"
#include "core/mathx.h"
#include "core/protocol.h"
#include "sim/orbit.h"

namespace sc::sim {

// ----------------------------------------------------------------- deterministic RNG
class Rng {
public:
    explicit Rng(uint64_t seed = 1) { Seed(seed); }
    void Seed(uint64_t s) { s_ = s * 0x9E3779B97F4A7C15ull + 0x1234567ull; for (int i = 0; i < 4; ++i) Next(); has_ = false; }
    uint64_t Next() { s_ ^= s_ >> 12; s_ ^= s_ << 25; s_ ^= s_ >> 27; return s_ * 0x2545F4914F6CDD1Dull; }
    double Uniform() { return (Next() >> 11) * (1.0 / 9007199254740992.0); }
    double Gauss() {
        if (has_) { has_ = false; return spare_; }
        double u, v, q;
        do { u = 2 * Uniform() - 1; v = 2 * Uniform() - 1; q = u * u + v * v; } while (q >= 1 || q == 0);
        double f = std::sqrt(-2 * std::log(q) / q);
        spare_ = v * f; has_ = true;
        return u * f;
    }
    Vec3d Gauss3() { double a = Gauss(), b = Gauss(), c = Gauss(); return {a, b, c}; }
private:
    uint64_t s_ = 1; double spare_ = 0; bool has_ = false;
};

// ----------------------------------------------------------------- parameters
struct WheelParams {
    double inertia = 5e-5, tq_max = 3e-3, w_max = 628.0, visc = 2e-7, coulomb = 2e-5, lag_tau = 0.02;
};
struct SpacecraftParams {
    double mass = 12.0;
    Mat3d J;                                   // truth inertia incl. products of inertia
    WheelParams wheel;
    double mtq_max = 0.4;
    Vec3d residual_dipole{0.02, -0.015, 0.01}; // A m^2
    double drag_area = 0.06, cd = 2.2;
    Vec3d cp_offset{0.01, 0.005, 0.02};        // centre of pressure minus centre of mass, m
    SpacecraftParams() {
        J = Mat3d::Diag(0.189, 0.231, 0.105);
        J.m[0][1] = J.m[1][0] = 0.002; J.m[0][2] = J.m[2][0] = -0.001; J.m[1][2] = J.m[2][1] = 0.003;
    }
};
struct SensorParams {
    double gyro_noise = 1.0e-4;     // rad/s/sqrt(Hz)
    double gyro_rrw = 3.0e-6;       // rad/s^2/sqrt(Hz) bias random walk
    double gyro_bias0 = 8e-4;       // rad/s (1 sigma) initial bias
    double gyro_scale = 1e-3;
    double st_sigma = 1.2e-4;       // rad per axis
    double st_sun_keepout = 35.0 * kDeg2Rad, st_earth_margin = 20.0 * kDeg2Rad, st_max_rate = 2.0 * kDeg2Rad;
    Vec3d st_boresight{0, 0, -1};
    double sun_sigma = 5e-3;        // rad
    double mag_sigma = 0.25;        // uT
    double mag_bias0 = 0.3;         // uT initial bias (1 sigma)
    double gps_pos_sigma = 3.0, gps_vel_sigma = 0.03;
    double tach_sigma = 0.05;       // rad/s
    int st_div = 10, sun_div = 5, mag_div = 5, gps_div = 50;  // sample every N steps of 20 ms
};
struct InitialConditions {
    Elements orbit;
    double jd0 = 0;
    Quatd q0;
    Vec3d w0{0.03, -0.02, 0.025};    // rad/s (about 3 deg/s tumble)
    Vec3d wheel0{0, 0, 0};
    InitialConditions() { jd0 = JulianDate(2026, 12, 19, 12, 0, 0); orbit.raan = 242.5 * kDeg2Rad;   // ~10:30 local time of ascending node: eclipses every orbit
         q0 = Normalized(Quatd(0.8, 0.3, -0.4, 0.3)); }
};

// ----------------------------------------------------------------- faults
struct Faults {
    Vec3d gyro_bias_add;  double gyro_noise_mult = 1; bool gyro_stuck = false, gyro_dead = false; double gyro_scale_err = 0;
    bool st_outage = false; double st_bias_deg = 0; double st_noise_mult = 1;
    bool sun_outage = false; double sun_bias_deg = 0;
    bool mag_outage = false; Vec3d mag_bias_uT; double mag_noise_mult = 1;
    bool gps_outage = false;
    bool wheel_stuck[3] = {false, false, false}; double wheel_eff[3] = {1, 1, 1}; double wheel_fric_mult[3] = {1, 1, 1};
    bool mtq_dead = false;
    Vec3d dist_torque;    // continuous external torque, N m
};

enum FaultKind {
    kFkGyroBias, kFkGyroStuck, kFkGyroDead, kFkGyroNoise, kFkStOutage, kFkStBias, kFkSunOutage, kFkSunBias, kFkMagBias, kFkMagOutage,
    kFkGpsOutage, kFkWheelStuckX, kFkWheelStuckY, kFkWheelStuckZ, kFkWheelDegraded, kFkWheelFriction, kFkMtqDead, kFkDisturbance, kFkCount
};
struct FaultInfo { const char* key; const char* name; const char* unit; double default_mag; double lo, hi; };
inline const FaultInfo& FaultCatalog(int k) {
    static const FaultInfo t[kFkCount] = {
        {"gyro_bias", "Gyro bias step", "deg/s", 0.5, 0.01, 5},      {"gyro_stuck", "Gyro stuck output", "", 0, 0, 0},
        {"gyro_dead", "Gyro dead (zeros)", "", 0, 0, 0},               {"gyro_noise", "Gyro noise increase", "x", 20, 1, 200},
        {"st_outage", "Star tracker outage", "", 0, 0, 0},             {"st_bias", "Star tracker misalignment", "deg", 2.0, 0.05, 30},
        {"sun_outage", "Sun sensor outage", "", 0, 0, 0},              {"sun_bias", "Sun sensor bias", "deg", 10, 0.1, 60},
        {"mag_bias", "Magnetometer bias", "uT", 15, 0.5, 60},          {"mag_outage", "Magnetometer outage", "", 0, 0, 0},
        {"gps_outage", "GPS outage", "", 0, 0, 0},                     {"wheel_x_stuck", "Wheel X jammed", "", 0, 0, 0},
        {"wheel_y_stuck", "Wheel Y jammed", "", 0, 0, 0},              {"wheel_z_stuck", "Wheel Z jammed", "", 0, 0, 0},
        {"wheel_degraded", "Wheel torque degraded", "%", 40, 5, 95},   {"wheel_friction", "Wheel friction increase", "x", 40, 1, 200},
        {"mtq_dead", "Magnetorquers dead", "", 0, 0, 0},               {"disturbance", "Disturbance torque", "uN m", 60, 1, 2000},
    };
    return t[k];
}
inline void SetFault(Faults& f, int kind, bool on, double mag) {
    switch (kind) {
        case kFkGyroBias: f.gyro_bias_add = on ? Vec3d(1, -0.6, 0.8) * (mag * kDeg2Rad / 1.12) : Vec3d(); break;
        case kFkGyroStuck: f.gyro_stuck = on; break;
        case kFkGyroDead: f.gyro_dead = on; break;
        case kFkGyroNoise: f.gyro_noise_mult = on ? mag : 1; break;
        case kFkStOutage: f.st_outage = on; break;
        case kFkStBias: f.st_bias_deg = on ? mag : 0; break;
        case kFkSunOutage: f.sun_outage = on; break;
        case kFkSunBias: f.sun_bias_deg = on ? mag : 0; break;
        case kFkMagBias: f.mag_bias_uT = on ? Vec3d(0.8, -0.5, 0.33) * mag : Vec3d(); break;
        case kFkMagOutage: f.mag_outage = on; break;
        case kFkGpsOutage: f.gps_outage = on; break;
        case kFkWheelStuckX: case kFkWheelStuckY: case kFkWheelStuckZ: f.wheel_stuck[kind - kFkWheelStuckX] = on; break;
        case kFkWheelDegraded: f.wheel_eff[0] = f.wheel_eff[1] = f.wheel_eff[2] = on ? 1.0 - mag / 100.0 : 1.0; break;
        case kFkWheelFriction: f.wheel_fric_mult[0] = f.wheel_fric_mult[1] = f.wheel_fric_mult[2] = on ? mag : 1.0; break;
        case kFkMtqDead: f.mtq_dead = on; break;
        case kFkDisturbance: f.dist_torque = on ? Vec3d(0.6, -0.5, 0.62) * (mag * 1e-6) : Vec3d(); break;
        default: break;
    }
}

// ----------------------------------------------------------------- truth state
struct Truth {
    double t = 0, jd = 0;
    Vec3d r, v;
    Quatd q;
    Vec3d w, wheel_w, wheel_tq;       // wheel_w: speed relative to the body; wheel_tq: motor torque (after lag)
    // derived (filled each step)
    Vec3d sun_eci, b_eci, b_body, tau_gg, tau_ext;
    bool eclipse = false;
    Geodetic geo;
    double gmst = 0;
    Vec3d wheel_h() const { return wheel_w; }
};

struct ActuatorCmd { Vec3d wheel_tq, mtq; };

struct State {
    Vec3d r, v; Quatd q; Vec3d w, om, tq;
};
struct Deriv {
    Vec3d r, v; Quatd q; Vec3d w, om, tq;
};

class World {
public:
    SpacecraftParams sc;
    SensorParams sens;
    InitialConditions ic;
    Faults faults;
    DipoleModel truth_field;  // perturbed relative to the flight software model
    Truth truth;
    uint32_t step_count = 0;
    double dt = 0.02;
    bool j2 = true, drag = true;

    void Reset(uint64_t seed) {
        rng_.Seed(seed);
        OrbitState os = ElementsToState(ic.orbit);
        truth = Truth();
        truth.jd = ic.jd0;
        truth.r = os.r; truth.v = os.v;
        truth.q = Normalized(ic.q0);
        truth.w = ic.w0;
        truth.wheel_w = ic.wheel0;
        faults = Faults();
        gyro_bias_ = rng_.Gauss3() * sens.gyro_bias0;
        mag_bias_ = rng_.Gauss3() * sens.mag_bias0;
        step_count = 0;
        // truth magnetic field: tilted by 2.5 deg and 3 % stronger than the onboard dipole
        DipoleModel nominal;
        Vec3d tilt_axis = Normalized(Cross(nominal.axis_ecef, Vec3d(0.3, 0.9, 0.2)));
        truth_field.axis_ecef = Normalized(Rotate(FromAxisAngle(tilt_axis, 2.5 * kDeg2Rad), nominal.axis_ecef));
        truth_field.b0 = nominal.b0 * 1.03;
        last_gyro_ = Vec3d();
        st_q_hold_ = truth.q; sun_hold_ = Vec3d(1, 0, 0); mag_hold_ = Vec3d(); gps_r_hold_ = truth.r; gps_v_hold_ = truth.v;
        Derive();
    }

    // Advance the physics by one step with the given actuator commands held constant.
    void Step(const ActuatorCmd& cmd, double h) {
        dt = h;
        Derive();
        cmd_ = cmd;
        if (faults.mtq_dead) cmd_.mtq = Vec3d();
        State s{truth.r, truth.v, truth.q, truth.w, truth.wheel_w, truth.wheel_tq};
        Deriv k1 = F(s), k2 = F(Add(s, k1, h / 2)), k3 = F(Add(s, k2, h / 2)), k4 = F(Add(s, k3, h));
        Deriv d;
        d.r = (k1.r + k2.r * 2.0 + k3.r * 2.0 + k4.r) * (1.0 / 6);
        d.v = (k1.v + k2.v * 2.0 + k3.v * 2.0 + k4.v) * (1.0 / 6);
        d.w = (k1.w + k2.w * 2.0 + k3.w * 2.0 + k4.w) * (1.0 / 6);
        d.om = (k1.om + k2.om * 2.0 + k3.om * 2.0 + k4.om) * (1.0 / 6);
        d.tq = (k1.tq + k2.tq * 2.0 + k3.tq * 2.0 + k4.tq) * (1.0 / 6);
        truth.r += d.r * h; truth.v += d.v * h; truth.w += d.w * h; truth.wheel_w += d.om * h; truth.wheel_tq += d.tq * h;
        // attitude: exact integration with the mean rate over the step
        truth.q = Integrate(truth.q, truth.w - d.w * (h / 2), h);
        for (int i = 0; i < 3; ++i) if (faults.wheel_stuck[i]) truth.wheel_w[i] *= std::exp(-10.0 * h);
        truth.t += h;
        truth.jd = ic.jd0 + truth.t / 86400.0;
        ++step_count;
        // gyro bias random walk
        gyro_bias_ += rng_.Gauss3() * (sens.gyro_rrw * std::sqrt(h));
        Derive();
    }

    // Instantaneous angular impulse (N m s), e.g. a micrometeoroid hit or thruster kick.
    void ApplyImpulse(const Vec3d& L) { truth.w += Inverse(sc.J) * L; }

    // Sample every sensor for the current state. Fresh-sample flags follow each sensor's rate.
    SensorMsg Sense(uint32_t seq) {
        SensorMsg m;
        m.seq = seq;
        m.t_ms = static_cast<uint32_t>(std::llround(truth.t * 1000.0));
        m.jd = truth.jd;
        const double rate_hz = 1.0 / dt;
        // gyro (every step)
        Vec3d g;
        if (faults.gyro_dead) g = Vec3d();
        else if (faults.gyro_stuck) g = last_gyro_;
        else {
            Vec3d bias = gyro_bias_ + faults.gyro_bias_add;
            g = (truth.w + bias) * (1.0 + sens.gyro_scale + faults.gyro_scale_err) + rng_.Gauss3() * (sens.gyro_noise * faults.gyro_noise_mult * std::sqrt(rate_hz));
        }
        last_gyro_ = g;
        m.gyro = g.as<float>();
        // magnetometer
        if (step_count % sens.mag_div == 0) {
            Vec3d b = truth.b_body * 1e6 + mag_bias_ + faults.mag_bias_uT + rng_.Gauss3() * (sens.mag_sigma * faults.mag_noise_mult);
            mag_hold_ = b;
            m.flags |= faults.mag_outage ? 0 : kSensMagValid;
        }
        m.mag = mag_hold_.as<float>();
        // sun sensor
        if (step_count % sens.sun_div == 0) {
            Vec3d s = RotateInv(truth.q, truth.sun_eci);
            s = Rotate(FromRotVec(rng_.Gauss3() * sens.sun_sigma + BiasVec(s, faults.sun_bias_deg)), s);
            sun_hold_ = s;
            if (!truth.eclipse && !faults.sun_outage) m.flags |= kSensSunValid;
        }
        m.sun = sun_hold_.as<float>();
        // star tracker
        if (step_count % sens.st_div == 0) {
            Vec3d bore_i = Rotate(truth.q, sens.st_boresight);
            bool sun_blind = AngleBetween(bore_i, truth.sun_eci) < sens.st_sun_keepout;
            double earth_ang = std::asin(Clamp(kRadiusEarth / Norm(truth.r), 0.0, 1.0));
            bool earth_blind = AngleBetween(bore_i, -truth.r) < earth_ang + sens.st_earth_margin;
            bool too_fast = Norm(truth.w) > sens.st_max_rate;
            Vec3d err = rng_.Gauss3() * (sens.st_sigma * faults.st_noise_mult);
            if (faults.st_bias_deg != 0) err += Vec3d(0.7, 0.5, 0.5) * (faults.st_bias_deg * kDeg2Rad / 0.995);
            st_q_hold_ = Normalized(truth.q * FromRotVec(err));
            if (!sun_blind && !earth_blind && !too_fast && !faults.st_outage) m.flags |= kSensStValid;
        }
        m.st = st_q_hold_.as<float>();
        // GPS
        if (step_count % sens.gps_div == 0) {
            gps_r_hold_ = truth.r + rng_.Gauss3() * sens.gps_pos_sigma;
            gps_v_hold_ = truth.v + rng_.Gauss3() * sens.gps_vel_sigma;
            if (!faults.gps_outage) m.flags |= kSensGpsValid;
        }
        m.pos = gps_r_hold_.as<float>();
        m.vel = gps_v_hold_.as<float>();
        m.wheel_w = (truth.wheel_w + rng_.Gauss3() * sens.tach_sigma).as<float>();
        m.flags |= kSensGyroValid;
        return m;
    }

    double GyroBiasTrue(int i) const { return gyro_bias_[i]; }
    Vec3d gyro_bias() const { return gyro_bias_ + faults.gyro_bias_add; }
    Vec3d WheelMomentum() const { return truth.wheel_w * sc.wheel.inertia; }
    Vec3d BodyMomentum() const { return sc.J * truth.w + WheelMomentum(); }

private:
    static State Add(const State& s, const Deriv& d, double h) {
        return {s.r + d.r * h, s.v + d.v * h, s.q, s.w + d.w * h, s.om + d.om * h, s.tq + d.tq * h};
    }
    static Vec3d BiasVec(const Vec3d& s, double deg) {
        Vec3d perp = Normalized(Cross(s, Vec3d(0.3, 0.2, 0.9)));
        return perp * (deg * kDeg2Rad);
    }

    // environment quantities that depend only on time are refreshed once per step
    void Derive() {
        truth.gmst = Gmst(truth.jd);
        truth.sun_eci = SunDirectionEci(truth.jd);
        truth.eclipse = InEclipse(truth.r, truth.sun_eci);
        truth.b_eci = truth_field.FieldEci(truth.r, truth.gmst);
        truth.b_body = RotateInv(truth.q, truth.b_eci);
        truth.geo = EcefToGeodetic(EciToEcef(truth.r, truth.gmst));
        Vec3d rb = RotateInv(truth.q, Normalized(truth.r));
        double n2 = kMuEarth / std::pow(Norm(truth.r), 3.0);
        truth.tau_gg = Cross(rb, sc.J * rb) * (3.0 * n2);
    }

    Vec3d Atmosphere(double alt) const {  // density kg/m^3 (crude exponential fit), returns {rho,0,0}
        if (alt < 150e3) return {1e-9, 0, 0};
        static const double h0[] = {150, 200, 250, 300, 400, 500, 600, 700, 800};
        static const double rho[] = {2.1e-9, 2.5e-10, 6.0e-11, 1.9e-11, 2.8e-12, 5.2e-13, 1.1e-13, 3.1e-14, 1.1e-14};
        double h = alt / 1e3;
        if (h >= 800) return {rho[8], 0, 0};
        int i = 0;
        while (h > h0[i + 1]) ++i;
        double f = (h - h0[i]) / (h0[i + 1] - h0[i]);
        return {std::exp(std::log(rho[i]) * (1 - f) + std::log(rho[i + 1]) * f), 0, 0};
    }

    Deriv F(const State& s) const {
        Deriv d;
        d.r = s.v;
        d.v = GravityAccel(s.r, j2);
        const WheelParams& wp = sc.wheel;
        // torques
        double rn = Norm(s.r);
        Vec3d rb = RotateInv(s.q, s.r / rn);
        Vec3d tgg = Cross(rb, sc.J * rb) * (3.0 * kMuEarth / (rn * rn * rn));
        Vec3d Beci = truth_field.FieldEci(s.r, truth.gmst);
        Vec3d Bb = RotateInv(s.q, Beci);
        Vec3d mtq = Cross(cmd_.mtq, Bb) + Cross(sc.residual_dipole, Bb);
        Vec3d taero;
        if (drag) {
            Vec3d vrel = s.v - Vec3d(-kEarthRate * s.r.y, kEarthRate * s.r.x, 0);
            double rho = Atmosphere(rn - kRadiusEarth).x;
            Vec3d vb = RotateInv(s.q, vrel);
            Vec3d F_b = vb * (-0.5 * rho * sc.cd * sc.drag_area * Norm(vb));
            taero = Cross(sc.cp_offset, F_b);
        }
        Vec3d text = tgg + mtq + taero + faults.dist_torque;
        // wheels
        Vec3d tq_net;     // net torque on each rotor (motor minus friction)
        Vec3d tq_target;
        for (int i = 0; i < 3; ++i) {
            double cmd = Clamp(cmd_.wheel_tq[i], -wp.tq_max, wp.tq_max) * faults.wheel_eff[i];
            double om = s.om[i];
            if (cmd * om > 0) cmd *= std::fmax(0.0, 1.0 - std::fabs(om) / wp.w_max);   // back-EMF
            tq_target[i] = cmd;
            double fr = (wp.visc * om + wp.coulomb * std::tanh(om / 0.5)) * faults.wheel_fric_mult[i];
            tq_net[i] = faults.wheel_stuck[i] ? 0.0 : s.tq[i] - fr;
        }
        d.tq = (tq_target - s.tq) * (1.0 / wp.lag_tau);
        Vec3d H = sc.J * s.w + s.om * wp.inertia;
        Vec3d rhs = text - Cross(s.w, H) - tq_net;
        Mat3d M = sc.J;
        for (int i = 0; i < 3; ++i) if (!faults.wheel_stuck[i]) M.m[i][i] -= wp.inertia;
        d.w = Inverse(M) * rhs;
        for (int i = 0; i < 3; ++i) d.om[i] = faults.wheel_stuck[i] ? 0.0 : tq_net[i] / wp.inertia - d.w[i];
        return d;
    }

    Rng rng_;
    ActuatorCmd cmd_;
    Vec3d gyro_bias_, mag_bias_, last_gyro_, sun_hold_, mag_hold_, gps_r_hold_, gps_v_hold_;
    Quatd st_q_hold_;
};

}  // namespace sc::sim
