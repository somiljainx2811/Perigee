// fsw.h - the onboard flight software "brain": estimation, guidance, control, fault detection,
// mode management and authenticated command execution. One instance runs per spacecraft, either
// inside the desktop app (software-in-the-loop) or on the ESP32 (hardware-in-the-loop). Both are
// the same source file.
//
// Frames / conventions: see mathx.h. Wheels are three orthogonal reaction wheels on the body axes
// (reaction torque on the body = -tau_wheel); three orthogonal magnetorquers are on the body axes.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

#include "core/ephemeris.h"
#include "core/estimator.h"
#include "core/mathx.h"
#include "core/protocol.h"

namespace sc {

struct FswParams {
    Mat3f J = Mat3f::Diag(0.18f, 0.22f, 0.10f);   // onboard inertia model (kg m^2); truth differs slightly
    float wheel_inertia = 5e-5f;                  // kg m^2
    float wheel_tq_max = 3e-3f;                   // N m
    float wheel_w_max = 628.0f;                   // rad/s (6000 rpm)
    float mtq_max = 0.4f;                         // A m^2 per axis
    EkfParams ekf;
    // PID, expressed per unit inertia:  u = J (kp e + ki int(e) + kd de)
    float kp = 0.35f, ki = 0.002f, kd = 1.0f;
    // LQR weights (per axis, double-integrator model, closed-form Riccati solution)
    float lqr_q_ang = 600.0f, lqr_q_rate = 20.0f, lqr_r = 1.1e5f;
    uint8_t ctrl = kCtrlLqr;
    float slew_wmax = 1.5f * float(kDeg2Rad);     // rad/s
    float slew_amax = 0.5f * float(kDeg2Rad);     // rad/s^2
    float bdot_gain = 25.0f;                      // A m^2 per rad/s
    float detumble_kd = 0.4f;                     // 1/s, wheel rate damping during detumble
    float detumble_exit_rate = 0.5f * float(kDeg2Rad);
    float safe_hold_s = 30.0f;                    // fault-free time before autonomous recovery
    uint8_t default_ops_mode = kModeNadir;
    bool auto_recover = true;
    uint8_t key[32] = {'P', 'E', 'R', 'I', 'G', 'E', 'E', '-', 'D', 'E', 'V', '-', 'K', 'E', 'Y', '-', 'C', 'H', 'A', 'N', 'G', 'E', '-', 'M', 'E', '-', '0', '0', '0', '0', '0', '1'};
};

// Closed-form LQR for the per-axis double integrator  x' = [0 1; 0 0] x + [0; 1/J] u,
// cost = int(q1 th^2 + q2 w^2 + r u^2):   k1 = sqrt(q1/r),   k2 = sqrt(q2/r + 2 J k1).
inline void LqrGains(float J, float q1, float q2, float r, float* k1, float* k2) {
    *k1 = std::sqrt(q1 / r);
    *k2 = std::sqrt(q2 / r + 2.0f * J * (*k1));
}

class FlightSoftware {
public:
    // Optional host/firmware hooks.
    uint32_t (*micros_fn)() = nullptr;

    // ---------------- observable state (read by telemetry and tests)
    Mode mode = kModeBoot;
    Mekf ekf;
    Quatf q_ref, q_goal;
    Vec3f w_ref, w_est, torque_cmd, mtq_cmd, wheel_w;
    float att_err_deg = 0, rate_err_dps = 0;
    uint32_t faults_active = 0, faults_latched = 0;
    float innov_st = 0, innov_sun = 0, innov_mag = 0;
    bool slewing = false, mom_dump = false, eclipse = false;
    bool used_st = false, used_sun = false, used_mag = false;
    uint8_t sensor_mask = kEnAll;
    uint32_t loop_us = 0, loop_us_max = 0, cpu_permille = 0;
    uint16_t cmd_ok = 0, cmd_auth_fail = 0, cmd_replay = 0, cmd_bad = 0, sens_rx = 0, sens_missed = 0;
    FswParams p;

    void Init(const FswParams& params, uint32_t now_ms) {
        p = params;
        boot_ms_ = now_ms;
        mode = kModeBoot;
        ops_mode_ = p.default_ops_mode;
        auto_recover_ = p.auto_recover;
        UpdateGains();
        PushEvent(kSevInfo, kEvBoot, 0, 0);
    }
    void UpdateGains() {
        for (int i = 0; i < 3; ++i) LqrGains(p.J.m[i][i], p.lqr_q_ang, p.lqr_q_rate, p.lqr_r, &k1_[i], &k2_[i]);
    }

    uint32_t last_counter() const { return last_counter_; }
    void set_last_counter(uint32_t c) { last_counter_ = c; }

    // Events produced since the last call; returns false when empty.
    bool PopEvent(EventMsg* e) {
        if (ev_head_ == ev_tail_) return false;
        *e = events_[ev_tail_];
        ev_tail_ = (ev_tail_ + 1) % kEvCap;
        return true;
    }

    // ------------------------------------------------------------------ main step
    ActuatorMsg Step(const SensorMsg& s, uint32_t now_ms) {
        const uint32_t t0 = micros_fn ? micros_fn() : 0;
        ++sens_rx;
        sens_timeout_ = false;
        float dt = first_step_ ? 0.02f : static_cast<float>(s.t_ms - last_t_ms_) * 1e-3f;
        if (!(dt > 0.0f)) dt = 0.02f;
        dt = Clamp(dt, 0.001f, 0.25f);
        first_step_ = false;
        last_t_ms_ = s.t_ms;
        last_sensor_now_ = now_ms;
        sim_t_ms_ = s.t_ms;
        time_s_ += dt;

        Navigate(s, dt);
        Estimate(s, dt);
        ManageModes(now_ms, dt);
        Vec3f wtq, mtq;
        Control(s, dt, &wtq, &mtq);
        Fdir(s, dt, now_ms);
        // Wheels flagged as failed are inhibited.
        for (int i = 0; i < 3; ++i) if (wheel_bad_ & (1u << i)) wtq[i] = 0;
        torque_cmd = wtq;
        mtq_cmd = mtq;
        prev_wheel_w_ = s.wheel_w;

        ActuatorMsg a;
        a.seq = s.seq;
        a.wheel_tq = wtq;
        a.mtq = mtq;
        a.mode = mode;
        a.flags = static_cast<uint8_t>((slewing ? 1 : 0) | (mom_dump ? 2 : 0));
        if (micros_fn) {
            uint32_t dtu = micros_fn() - t0;
            a.exec_us = dtu;
            loop_us = dtu;
            if (dtu > loop_us_max) loop_us_max = dtu;
            cpu_permille = static_cast<uint32_t>(Clamp(dtu / (dt * 1e3f) * 1.0f, 0.0f, 1000.0f));
        }
        return a;
    }

    // Called by the node when no sensor packet arrived for a while (wall/uptime clock).
    void OnSensorTimeout(uint32_t now_ms) {
        if (!sens_timeout_ && sens_rx > 0) { sens_timeout_ = true; ++sens_missed; }
        timeout_s_ = static_cast<float>(now_ms - last_sensor_now_) * 1e-3f;
        Raise(kFaultSensTimeout, 0, timeout_s_);
        if (timeout_s_ > 5.0f && mode != kModeSafe && mode != kModeBoot) EnterSafe(0, timeout_s_);
    }
    void OnSensorResumed() {
        if (faults_active & kFaultSensTimeout) Clear(kFaultSensTimeout);
        timeout_s_ = 0;
    }
    void NoteRxCrcError(uint32_t now_ms) { crc_times_[crc_idx_++ % 8] = now_ms; }

    TelemetryMsg MakeTelemetry(uint32_t uptime_ms, uint32_t heap_free, uint16_t rx_crc_err) const {
        TelemetryMsg t;
        t.seq = ++tm_seq_;
        t.uptime_ms = uptime_ms;
        t.sim_t_ms = sim_t_ms_;
        t.mode = mode;
        t.ctrl = p.ctrl;
        t.sensor_mask = sensor_mask;
        t.flags = static_cast<uint8_t>((slewing ? kTfSlewing : 0) | (ekf.initialized ? kTfEkfInit : 0) | (auto_recover_ ? kTfAutoRecover : 0) |
                                       (mom_dump ? kTfMomDump : 0) | (used_st ? kTfUsedSt : 0) | (used_sun ? kTfUsedSun : 0) |
                                       (used_mag ? kTfUsedMag : 0) | (eclipse ? kTfEclipse : 0));
        t.faults_active = faults_active;
        t.faults_latched = faults_latched;
        t.q_est = ekf.q;
        t.q_ref = q_ref;
        t.w_est = w_est;
        t.bias = ekf.bias;
        t.w_ref = w_ref;
        t.att_err_deg = att_err_deg;
        t.rate_err_dps = rate_err_dps;
        t.wheel_w = wheel_w;
        t.wheel_tq = torque_cmd;
        t.mtq = mtq_cmd;
        t.sigma_deg = ekf.SigmaDeg();
        t.bias_sigma_dps = ekf.BiasSigmaDps();
        t.innov_st_deg = innov_st;
        t.innov_sun_deg = innov_sun;
        t.innov_mag_deg = innov_mag;
        t.loop_us = static_cast<uint16_t>(loop_us > 65535 ? 65535 : loop_us);
        t.loop_us_max = static_cast<uint16_t>(loop_us_max > 65535 ? 65535 : loop_us_max);
        t.cpu_permille = static_cast<uint16_t>(cpu_permille);
        t.heap_free = heap_free;
        t.cmd_ok = cmd_ok; t.cmd_auth_fail = cmd_auth_fail; t.cmd_replay = cmd_replay; t.cmd_bad = cmd_bad;
        t.sens_rx = sens_rx; t.rx_crc_err = rx_crc_err; t.sens_missed = sens_missed;
        return t;
    }

    // ------------------------------------------------------------------ telecommand
    // Verifies authentication and replay protection, then executes. Returns the disposition.
    CmdResult ProcessCommand(const CommandMsg& c, uint32_t now_ms) {
        if (!c.Verify(p.key, sizeof(p.key))) {
            ++cmd_auth_fail;
            NoteAuthFailure(now_ms);
            PushEvent(kSevWarn, kEvAuthReject, c.id, static_cast<float>(c.counter));
            return kResBadAuth;
        }
        if (c.counter <= last_counter_) {
            ++cmd_replay;
            NoteAuthFailure(now_ms);
            PushEvent(kSevWarn, kEvReplayReject, c.id, static_cast<float>(c.counter));
            return kResReplay;
        }
        last_counter_ = c.counter;
        CmdResult r = Execute(c);
        if (r == kResOk) { ++cmd_ok; PushEvent(kSevInfo, kEvCommandOk, c.id, 0); }
        else ++cmd_bad;
        return r;
    }

    uint32_t last_sensor_now() const { return last_sensor_now_; }
    float TimeSeconds() const { return time_s_; }
    bool AutoRecover() const { return auto_recover_; }
    uint8_t OpsMode() const { return ops_mode_; }
    Vec3f WheelMomentum() const { return wheel_w * p.wheel_inertia; }
    const Vec3d& orbit_r() const { return r_; }
    const Vec3d& orbit_v() const { return v_; }
    uint8_t wheel_bad_mask() const { return static_cast<uint8_t>(wheel_bad_); }

private:
    // ------------------------------------------------------------------ navigation (orbit + ephemeris)
    void Navigate(const SensorMsg& s, float dt) {
        if (Finite(s.wheel_w)) wheel_w = s.wheel_w;
        if ((s.flags & kSensGpsValid) && Finite(s.pos) && Finite(s.vel)) {
            Vec3d rg = s.pos.as<double>(), vg = s.vel.as<double>();
            double rn = Norm(rg);
            if (rn > 0.9 * kRadiusEarth && rn < 8.0 * kRadiusEarth && Norm(vg) < 2.0e4) {   // physically plausible fix only
                if (!orbit_init_) { r_ = rg; v_ = vg; orbit_init_ = true; }
                else { r_ += (rg - r_) * 0.2; v_ += (vg - v_) * 0.05; }
                last_gps_s_ = time_s_;
            }
        }
        if (orbit_init_) {
            PropagateOrbit(dt);
            double rn = Norm(r_);
            if (!Finite(r_) || !Finite(v_) || rn < 0.5 * kRadiusEarth || rn > 20.0 * kRadiusEarth) orbit_init_ = false;   // diverged: re-acquire from GPS
        }
        if (std::isfinite(s.jd) && s.jd > 2.4e6 && s.jd < 2.9e6) jd_ = s.jd;
        if (!ephem_valid_ || time_s_ - ephem_t_ >= 1.0f) {
            ephem_t_ = time_s_;
            ephem_valid_ = true;
            double gm = Gmst(jd_);
            sun_eci_ = SunDirectionEci(jd_).as<float>();
            m_eci_ = EcefToEci(dipole_.axis_ecef, gm).as<float>();
            gmst_ = gm;
        }
        eclipse = orbit_init_ && InEclipse(r_, sun_eci_.as<double>());
    }
    static Vec3d Accel(const Vec3d& r) { return GravityAccel(r, true); }
    void PropagateOrbit(float dt) {
        double h = dt;
        Vec3d k1r = v_, k1v = Accel(r_);
        Vec3d k2r = v_ + k1v * (h / 2), k2v = Accel(r_ + k1r * (h / 2));
        Vec3d k3r = v_ + k2v * (h / 2), k3v = Accel(r_ + k2r * (h / 2));
        Vec3d k4r = v_ + k3v * h, k4v = Accel(r_ + k3r * h);
        r_ += (k1r + k2r * 2.0 + k3r * 2.0 + k4r) * (h / 6);
        v_ += (k1v + k2v * 2.0 + k3v * 2.0 + k4v) * (h / 6);
    }
    Vec3f ModelFieldDirEci() const {
        if (!orbit_init_) return Vec3f(0, 0, 1);
        Vec3f rh = Normalized(r_.as<float>());
        return Normalized(rh * (3.0f * Dot(m_eci_, rh)) - m_eci_);
    }

    // ------------------------------------------------------------------ estimation
    void Estimate(const SensorMsg& s, float dt) {
        used_st = used_sun = used_mag = false;
        // ---- gyro screening
        Vec3f g = s.gyro;
        bool gyro_enabled = (sensor_mask & kEnGyro) != 0;
        gyro_ok_ = gyro_enabled && Finite(g) && std::fabs(g.x) < 6.0f && std::fabs(g.y) < 6.0f && std::fabs(g.z) < 6.0f;
        if (!Finite(g) || std::fabs(g.x) >= 6.0f || std::fabs(g.y) >= 6.0f || std::fabs(g.z) >= 6.0f) Raise(kFaultGyroRange, 0, Norm(g));
        else if (faults_active & kFaultGyroRange) Clear(kFaultGyroRange);
        if (Finite(g) && g.x == last_gyro_.x && g.y == last_gyro_.y && g.z == last_gyro_.z) ++gyro_same_;
        else gyro_same_ = 0;
        last_gyro_ = g;
        if (gyro_same_ >= 25) { gyro_ok_ = false; Raise(kFaultGyroStuck, 0, 0); }
        else if (faults_active & kFaultGyroStuck) Clear(kFaultGyroStuck);

        // ---- initialisation
        if (!ekf.initialized && orbit_init_) TryInit(s);
        if (!ekf.initialized) { w_est = gyro_ok_ ? g : Vec3f(); return; }

        // ---- covariance floor: without a recent star-tracker fix the attitude is only as good as the sun / field models
        {
            // Only until the first star-tracker lock: a sun+magnetometer solution is far less accurate than its
            // covariance suggests. Afterwards the gyro-calibrated filter must coast through sensor outages.
            float since = time_s_ - init_time_s_;
            ekf.att_floor = st_locked_ ? 0.0f : Clamp((since - 10.0f) / 20.0f, 0.0f, 1.0f) * p.ekf.att_floor_deg * float(kDeg2Rad);
        }
        // ---- gyro trust management: never learn bias from an untrusted gyro, restore the last good bias afterwards
        ekf.freeze_bias = !gyro_ok_;
        if (gyro_ok_ && !gyro_was_ok_) { ekf.bias = bias_good_; ekf.Inflate(1.0f * float(kDeg2Rad), 0.1f * float(kDeg2Rad)); }
        if (gyro_ok_ && (time_s_ - bias_save_t_ > 1.0f) && ekf.BiasSigmaDps() < 0.05f) { bias_good_ = ekf.bias; bias_save_t_ = time_s_; }
        gyro_was_ok_ = gyro_ok_;
        // ---- propagate
        Quatf q_prev = ekf.q;
        if (gyro_ok_) ekf.Predict(g, dt, p.ekf, 1.0f);
        else ekf.Predict(ekf.bias, dt, p.ekf, 400.0f);   // no rate information: grow uncertainty fast
        if (gyro_ok_) w_est = g - ekf.bias;
        else {  // degraded rate from the attitude solution
            Vec3f fd = ToRotVec(Conj(q_prev) * ekf.q) / dt;
            w_fd_ += (fd - w_fd_) * Clamp(dt / 0.5f, 0.0f, 1.0f);
            w_est = w_fd_;
        }

        // ---- measurement updates
        if ((s.flags & kSensStValid) && (sensor_mask & kEnStarTracker) && Finite(s.st) && std::fabs(Norm(s.st) - 1.0f) < 0.1f) {
            last_st_valid_s_ = time_s_;
            if (st_failed_) {
                // shadow test: a sensor declared failed is re-admitted after 10 consecutive consistent samples
                st_shadow_ok_ = ekf.TestQuat(s.st, 0.02f, p.ekf.gate_chi2) ? st_shadow_ok_ + 1 : 0;
                if (st_shadow_ok_ >= 10) { st_failed_ = false; ekf.Inflate(1.0f * float(kDeg2Rad), 0.0f); st_reject_run_ = 0; st_consec_reject_ = 0; PushEvent(kSevInfo, kEvSensorMask, -kEnStarTracker, 0); }
            } else {
                UpdateResult r = ekf.UpdateQuat(s.st, p.ekf.st_sigma, p.ekf.gate_chi2);
                innov_st = r.innov_deg;
                used_st = r.used;
                if (r.rejected) {
                    if (st_reject_run_ == 0) st_reject_start_ = time_s_;
                    if (st_consec_reject_ == 0) st_innov0_ = r.innov_deg;
                    ++st_reject_run_; ++st_consec_reject_; st_accept_run_ = 0;
                    if (st_reject_run_ == 5) PushEvent(kSevWarn, kEvStOutlier, 0, r.innov_deg);
                    // A biased tracker disagrees by a constant amount; a drifting filter disagrees by a growing amount.
                    // (The sun sensor cannot vouch for the filter: it is blind to rotation about the sun line.)
                    st_growing_ = r.innov_deg > 1.5f * st_innov0_ + 0.3f;
                    bool sun_vouches = !eclipse && (time_s_ - last_sun_accept_s_ < 3.0f);
                    bool long_gap = time_s_ - last_st_accept_s_ > 60.0f;   // vector-only attitude: the tracker is the more accurate sensor
                    if (st_consec_reject_ >= 3 && (st_growing_ || !sun_vouches || long_gap) && time_s_ - last_inflate_s_ > 2.0f) {
                        float widen = st_growing_ ? Clamp(0.7f * r.innov_deg * float(kDeg2Rad), 1.0f * float(kDeg2Rad), 20.0f * float(kDeg2Rad)) : 1.0f * float(kDeg2Rad);
                        ekf.Inflate(widen, 0.15f * float(kDeg2Rad));
                        last_inflate_s_ = time_s_;
                    }
                } else if (r.used) {
                    st_consec_reject_ = 0;
                    if (++st_accept_run_ >= 10) st_reject_run_ = 0;
                    last_st_accept_s_ = time_s_;
                    st_locked_ = true;
                }
            }
        }
        if ((s.flags & kSensSunValid) && (sensor_mask & kEnSun) && !eclipse && Finite(s.sun) && Norm(s.sun) > 0.5f) {
            UpdateResult r = ekf.UpdateVector(Normalized(s.sun), sun_eci_, p.ekf.sun_sigma, p.ekf.gate_chi2);
            innov_sun = r.innov_deg;
            used_sun = r.used;
            if (r.rejected) ++sun_reject_run_; else if (r.used) { sun_reject_run_ = 0; last_sun_accept_s_ = time_s_; }
        }
        if ((s.flags & kSensMagValid) && (sensor_mask & kEnMag) && (!st_locked_ || time_s_ >= mag_next_t_)) {
            mag_next_t_ = time_s_ + (st_locked_ ? p.ekf.mag_period_s : 0.0f);
            float bn = Norm(s.mag);
            Vec3f bdir = Normalized(ModelFieldDirEci());
            bool norm_ok = Finite(s.mag) && bn > 8.0f && bn < 90.0f;  // microtesla, LEO field is 20-50
            if (norm_ok) {
                UpdateResult r = ekf.UpdateVector(s.mag / bn, bdir, p.ekf.mag_sigma, p.ekf.gate_chi2, false);   // field-model error is systematic: never learn gyro bias from it
                innov_mag = r.innov_deg;
                used_mag = r.used;
                if (r.rejected) ++mag_reject_run_; else if (r.used) { mag_reject_run_ = 0; last_mag_accept_s_ = time_s_; }
            } else ++mag_reject_run_;
        }
        if (s.flags & kSensMagValid) NoteMag(s.mag, dt);
    }

    void TryInit(const SensorMsg& s) {
        Quatf q0;
        if ((s.flags & kSensStValid) && (sensor_mask & kEnStarTracker) && Finite(s.st) && std::fabs(Norm(s.st) - 1.0f) < 0.1f && !st_failed_) {
            ekf.Init(s.st, 4.0f * p.ekf.st_sigma, p.ekf.init_bias_sigma);
            last_st_accept_s_ = time_s_;
            st_locked_ = true;
        } else if ((s.flags & kSensSunValid) && (s.flags & kSensMagValid) && !eclipse && (sensor_mask & kEnSun) && (sensor_mask & kEnMag) && Finite(s.sun) && Finite(s.mag) && Norm(s.sun) > 0.5f && Norm(s.mag) > 1.0f &&
                   Triad(Normalized(s.sun), Normalized(s.mag), sun_eci_, ModelFieldDirEci(), &q0)) {
            ekf.Init(q0, p.ekf.init_att_sigma, p.ekf.init_bias_sigma);
            last_st_accept_s_ = time_s_ - 100.0f;
            st_locked_ = false;   // vector-sensor solution: keep the covariance floor until a star-tracker lock
        } else return;
        init_time_s_ = time_s_;
        q_ref = ekf.q;
        q_goal = ekf.q;
        w_ref = Vec3f();
        PushEvent(kSevInfo, kEvEkfInit, 0, 0);
    }

    // ------------------------------------------------------------------ B-dot support
    void NoteMag(const Vec3f& mag_uT, float dt) {
        float n = Norm(mag_uT);
        if (n < 1.0f) return;
        Vec3f b = mag_uT / n;
        if (!bd_valid_) { for (auto& h : bd_hist_) h = b; bd_valid_ = true; bd_t_ = 0; }
        bd_t_ += dt;
        bd_latest_ = b;
        if (bd_t_ >= 0.5f) {
            bd_t_ = 0;
            for (int i = 0; i < 4; ++i) bd_hist_[i] = bd_hist_[i + 1];
            bd_hist_[4] = b;
        }
        bdot_ = (bd_hist_[4] - bd_hist_[0]) / 2.0f;  // unit-vector rate, 1/s
    }

    // ------------------------------------------------------------------ mode management
    bool IsOps(uint8_t m) const { return m >= kModeSun && m <= kModeTrack; }
    void EnterMode(Mode m, int32_t arg = 0) {
        if (m == mode) return;
        Mode old = mode;
        mode = m;
        int_err_ = Vec3f();
        goal_valid_ = false;
        PushEvent(kSevInfo, kEvModeChange, static_cast<int32_t>(m) | (static_cast<int32_t>(old) << 8), static_cast<float>(arg));
        if (IsOps(m) && ekf.initialized) { q_ref = ekf.q; w_ref = w_est; ref_valid_ = true; }
        stable_s_ = 0;
        if (m == kModeDetumble) { rate_ok_s_ = 0; detumble_t_ = 0; }
    }
    void EnterSafe(uint32_t cause, float value) {
        if (mode == kModeSafe) return;
        if (IsOps(mode)) prev_ops_ = mode;
        else if (mode == kModeDetumble || mode == kModeBoot) prev_ops_ = ops_mode_;
        PushEvent(kSevCrit, kEvSafeEntered, static_cast<int32_t>(cause), value);
        safe_clear_s_ = 0;
        EnterMode(kModeSafe, static_cast<int32_t>(cause));
    }
    static constexpr uint32_t kCriticalMask = kFaultGyroRange | kFaultGyroStuck | kFaultEkfDiverged | kFaultWheelStuck | kFaultAttErr |
                                              kFaultWheelOverspeed;

    void ManageModes(uint32_t now_ms, float dt) {
        (void)now_ms;
        if (mode == kModeBoot) {
            if (time_s_ >= 1.0f) EnterMode(kModeDetumble);
            return;
        }
        const uint32_t crit = faults_active & kCriticalMask;
        if (IsOps(mode) && crit) { EnterSafe(crit, 0); return; }
        if (mode == kModeSafe) {
            if (crit) safe_clear_s_ = 0; else safe_clear_s_ += dt;
            if (auto_recover_ && safe_clear_s_ >= p.safe_hold_s) {
                PushEvent(kSevInfo, kEvRecovered, 0, safe_clear_s_);
                EnterMode(ekf.initialized ? static_cast<Mode>(prev_ops_) : kModeDetumble);
            }
            return;
        }
        if (mode == kModeDetumble) {
            detumble_t_ += dt;
            bool slow = ekf.initialized && gyro_ok_ && Norm(w_est) < p.detumble_exit_rate;
            if (slow) rate_ok_s_ += dt; else rate_ok_s_ = 0;
            if (rate_ok_s_ > 20.0f && !crit) EnterMode(static_cast<Mode>(ops_mode_));
            return;
        }
        if (IsOps(mode) && !ekf.initialized) EnterMode(kModeDetumble);
    }

    // ------------------------------------------------------------------ guidance + control
    void ComputeGoal(Quatf* q, Vec3f* w, bool* have_ff) {
        *have_ff = false;
        *w = Vec3f();
        Vec3f r = r_.as<float>(), v = v_.as<float>();
        Vec3f rh = Normalized(r);
        switch (mode) {
            case kModeNadir: {
                Mat3f R = FrameFromTwoAxes<float>(-rh, 2, v, 0);
                *q = FromDcm(R);
                Vec3f w_orb_i = Cross(r, v) / Dot(r, r);
                *w = RotateInv(*q, w_orb_i);
                *have_ff = true;
                break;
            }
            case kModeSun: {
                Mat3f R = FrameFromTwoAxes<float>(sun_eci_, 0, -rh, 2);
                *q = FromDcm(R);
                break;
            }
            case kModeTrack: {
                Vec3d tgt_ecef = GeodeticToEcef(tgt_lat_, tgt_lon_, tgt_alt_);
                Vec3f tgt = EcefToEci(tgt_ecef, gmst_ + kEarthRate * (time_s_ - ephem_t_)).as<float>();
                Vec3f los = tgt - r;
                Mat3f R = FrameFromTwoAxes<float>(los, 2, v, 0);
                *q = FromDcm(R);
                break;
            }
            case kModeInertial: *q = q_target_; break;
            default: *q = q_ref; break;
        }
    }

    void Guidance(float dt) {
        Quatf qg;
        Vec3f wg;
        bool ff;
        ComputeGoal(&qg, &wg, &ff);
        // finite-difference feed-forward for modes without an analytic rate
        if (!ff) {
            if (goal_valid_) {
                Vec3f fd = ToRotVec(Conj(q_goal) * qg) / dt;
                w_goal_f_ += (fd - w_goal_f_) * Clamp(dt / 0.5f, 0.0f, 1.0f);
            } else w_goal_f_ = Vec3f();
            wg = (mode == kModeInertial) ? Vec3f() : w_goal_f_;
        }
        q_goal = qg;
        goal_valid_ = true;
        if (!ref_valid_) { q_ref = ekf.q; w_ref = w_est; ref_valid_ = true; }
        // rate- and acceleration-limited eigen-axis slew of the reference towards the goal
        Vec3f e = ErrorVec(q_ref, qg);
        float ang = Norm(e);
        Vec3f axis = ang > 1e-7f ? e / ang : Vec3f();
        float v_des = std::fmin(p.slew_wmax, std::fmin(0.9f * std::sqrt(2.0f * p.slew_amax * ang), 1.2f * ang * 2.0f));
        Vec3f w_des = axis * v_des + wg;
        Vec3f dw = w_des - w_ref;
        float dn = Norm(dw), lim = p.slew_amax * dt;
        if (dn > lim) dw = dw * (lim / dn);
        w_ref += dw;
        q_ref = Integrate(q_ref, w_ref, dt);
        if (ang < 1e-4f && Norm(w_ref - wg) < 2e-4f) { q_ref = qg; w_ref = wg; }
        bool was = slewing;
        slewing = ang > 0.35f * float(kDeg2Rad);
        if (was && !slewing) PushEvent(kSevInfo, kEvSlewDone, static_cast<int32_t>(mode), 0);
    }

    Vec3f Gyroscopic() const {
        Vec3f h = p.J * w_est + wheel_w * p.wheel_inertia;
        return Cross(w_est, h);
    }

    void Control(const SensorMsg& s, float dt, Vec3f* wtq, Vec3f* mtq) {
        *wtq = Vec3f();
        *mtq = Vec3f();
        const bool pointing = IsOps(mode) && ekf.initialized;
        if (!pointing) {
            ref_valid_ = false;
            goal_valid_ = false;
            slewing = false;
            att_err_deg = 0; rate_err_dps = 0;
            if (mode == kModeDetumble || mode == kModeSafe || mode == kModeBoot) *mtq = BdotLaw(s);
            if (mode == kModeSafe) {   // hold wheel speeds: bearing friction would otherwise bleed momentum into the body
                if (!hold_valid_) { wheel_hold_ = wheel_w; hold_valid_ = true; }
                for (int i = 0; i < 3; ++i) (*wtq)[i] = Clamp(-2e-5f * (wheel_w[i] - wheel_hold_[i]), -p.wheel_tq_max, p.wheel_tq_max) +
                                                         (std::fabs(wheel_w[i]) > 1.0f ? 2.2e-5f * Sign(wheel_w[i]) : 0.0f);
            } else hold_valid_ = false;
            if (mode == kModeDetumble && gyro_ok_ && (sensor_mask & kEnGyro)) {   // wheels absorb the tumble momentum quickly
                // no attitude knowledge for a minute (eclipse + star tracker blinded): slow search rotation to sweep the tracker over the sky
                Vec3f w_tgt;
                if (!ekf.initialized && detumble_t_ > 60.0f) w_tgt = Vec3f(0.5f, 0.6f, 0.62f) * (0.4f * float(kDeg2Rad));
                Vec3f u = p.J * ((w_est - w_tgt) * (-p.detumble_kd));
                Vec3f tw = -(u + Gyroscopic());
                for (int i = 0; i < 3; ++i) {
                    tw[i] = Clamp(tw[i], -p.wheel_tq_max, p.wheel_tq_max);
                    if (std::fabs(wheel_w[i]) >= p.wheel_w_max * 0.9f && tw[i] * wheel_w[i] > 0) tw[i] = 0;
                }
                if (Finite(tw)) *wtq = tw;
            }
            q_ref = ekf.q;
            w_ref = Vec3f();
            return;
        }
        Guidance(dt);
        Vec3f th = ErrorVec(ekf.q, q_ref);        // body-frame attitude error
        Vec3f we = w_ref - w_est;
        att_err_deg = Norm(th) * float(kRad2Deg);
        rate_err_dps = Norm(we) * float(kRad2Deg);
        Vec3f u;
        if (p.ctrl == kCtrlPid) {
            if (Norm(th) < 10.0f * float(kDeg2Rad)) { int_err_ += th * dt; for (int i = 0; i < 3; ++i) int_err_[i] = Clamp(int_err_[i], -0.15f, 0.15f); }
            u = p.J * (th * p.kp + we * p.kd + int_err_ * p.ki);
        } else {
            u = Vec3f(k1_[0] * th.x + k2_[0] * we.x, k1_[1] * th.y + k2_[1] * we.y, k1_[2] * th.z + k2_[2] * we.z);
        }
        // body torque request (feedback + gyroscopic cancellation); the wheel reacts with the opposite sign
        Vec3f tau_body = u + Gyroscopic();
        Vec3f tw = -tau_body;
        // wheel limits: torque cap and no torque that pushes a wheel past its speed limit
        for (int i = 0; i < 3; ++i) {
            tw[i] = Clamp(tw[i], -p.wheel_tq_max, p.wheel_tq_max);
            if (std::fabs(wheel_w[i]) >= p.wheel_w_max * 0.99f && tw[i] * wheel_w[i] > 0) tw[i] = 0;
        }
        *wtq = tw;
        if (!Finite(*wtq)) *wtq = Vec3f();
        // momentum management with the magnetorquers
        float hmax = p.wheel_inertia * p.wheel_w_max;
        float hfrac = std::fmax(std::fabs(wheel_w.x), std::fmax(std::fabs(wheel_w.y), std::fabs(wheel_w.z))) * p.wheel_inertia / hmax;
        if (!mom_dump && hfrac > 0.65f && manual_dump_ != 2) { mom_dump = true; PushEvent(kSevInfo, kEvMomDumpStart, 0, hfrac); }
        if (manual_dump_ == 1 && !mom_dump) { mom_dump = true; PushEvent(kSevInfo, kEvMomDumpStart, 1, hfrac); }
        if (mom_dump && hfrac < 0.15f && manual_dump_ != 1) { mom_dump = false; PushEvent(kSevInfo, kEvMomDumpEnd, 0, hfrac); }
        if (mom_dump) {
            Vec3f B = s.mag * 1e-6f;
            float bn2 = Dot(B, B);
            if (bn2 > 1e-14f) {
                Vec3f h = wheel_w * p.wheel_inertia;
                Vec3f m = Cross(B, h) * (-0.03f / bn2);  // commands torque = -k h_perp with k = 0.03 1/s
                float peak = std::fmax(std::fabs(m.x), std::fmax(std::fabs(m.y), std::fabs(m.z)));
                if (peak > p.mtq_max) m = m * (p.mtq_max / peak);
                *mtq = m;
            }
        }
    }

    Vec3f BdotLaw(const SensorMsg& s) const {
        if (!(s.flags & kSensMagValid) || !(sensor_mask & kEnMag)) return Vec3f();
        float bn = Norm(s.mag);
        if (bn < 1.0f) return Vec3f();
        Vec3f bh = s.mag / bn;
        Vec3f m;
        if (gyro_ok_ && (sensor_mask & kEnGyro)) m = Cross(w_est_for_bdot(s), bh) * p.bdot_gain;
        else m = bdot_ * (-p.bdot_gain);
        float peak = std::fmax(std::fabs(m.x), std::fmax(std::fabs(m.y), std::fabs(m.z)));
        if (peak > p.mtq_max) m = m * (p.mtq_max / peak);
        return Finite(m) ? m : Vec3f();
    }
    Vec3f w_est_for_bdot(const SensorMsg& s) const { return ekf.initialized ? w_est : s.gyro - ekf.bias; }

    // ------------------------------------------------------------------ FDIR
    void Raise(uint32_t bit, int32_t arg, float value) {
        if (!(faults_active & bit)) {
            faults_active |= bit;
            if (!(faults_latched & bit)) { /* first occurrence since clear */ }
            faults_latched |= bit;
            int idx = 0;
            while (idx < 31 && !((bit >> idx) & 1u)) ++idx;
            PushEvent((bit & kCriticalMask) ? kSevCrit : kSevWarn, kEvFaultRaised, idx | (arg << 8), value);
        }
    }
    void Clear(uint32_t bit) {
        if (faults_active & bit) {
            faults_active &= ~bit;
            int idx = 0;
            while (idx < 31 && !((bit >> idx) & 1u)) ++idx;
            PushEvent(kSevInfo, kEvFaultCleared, idx, 0);
        }
    }
    void Fdir(const SensorMsg& s, float dt, uint32_t now_ms) {
        // --- star tracker: rejection run, long outage, and sensor failure declaration
        if (st_reject_run_ >= 5) Raise(kFaultStReject, 0, innov_st);
        else if (st_reject_run_ == 0) Clear(kFaultStReject);
        if (ekf.initialized && st_reject_run_ >= 5 && time_s_ - st_reject_start_ > 30.0f && !st_failed_) {   // 30 s of continuous rejection
            bool others_agree = ((time_s_ - last_sun_accept_s_ < 10.0f) || (time_s_ - last_mag_accept_s_ < 10.0f)) && !st_growing_;
            if (others_agree) { st_failed_ = true; PushEvent(kSevWarn, kEvSensorMask, kEnStarTracker, 0); }   // star tracker declared failed
            else { ResetFilter(); }                                                   // the filter, not the sensor, is wrong
            st_reject_run_ = 0;
        }
        if (IsOps(mode) && ekf.initialized && time_s_ - last_st_valid_s_ > 180.0f && time_s_ > 180.0f) Raise(kFaultStLost, 0, time_s_ - last_st_valid_s_);
        else if (time_s_ - last_st_valid_s_ < 5.0f) Clear(kFaultStLost);
        // --- sun / magnetometer
        if (sun_reject_run_ >= 25) Raise(kFaultSunReject, 0, innov_sun); else if (sun_reject_run_ == 0) Clear(kFaultSunReject);
        if (mag_reject_run_ >= 25) Raise(kFaultMagReject, 0, innov_mag); else if (mag_reject_run_ == 0) Clear(kFaultMagReject);
        // --- gyro bias sanity
        if (ekf.initialized && Norm(ekf.bias) > 0.5f * float(kDeg2Rad)) Raise(kFaultGyroBias, 0, Norm(ekf.bias) * float(kRad2Deg));
        else if (Norm(ekf.bias) < 0.3f * float(kDeg2Rad)) Clear(kFaultGyroBias);
        // --- filter health
        bool ekf_bad = !ekf.Healthy() || (ekf.initialized && (ekf.SigmaDeg().x > 25.0f || ekf.SigmaDeg().y > 25.0f || ekf.SigmaDeg().z > 25.0f));
        if (ekf_bad) { Raise(kFaultEkfDiverged, 0, 0); if (!ekf.Healthy()) ResetFilter(); } else Clear(kFaultEkfDiverged);
        // --- wheels
        const float wmax = p.wheel_w_max;
        float peak = std::fmax(std::fabs(s.wheel_w.x), std::fmax(std::fabs(s.wheel_w.y), std::fabs(s.wheel_w.z)));
        if (peak > 0.85f * wmax) Raise(kFaultWheelSat, 0, peak / wmax); else if (peak < 0.7f * wmax) Clear(kFaultWheelSat);
        if (peak > 0.995f * wmax) Raise(kFaultWheelOverspeed, 0, peak / wmax); else if (peak < 0.9f * wmax) Clear(kFaultWheelOverspeed);
        for (int i = 0; i < 3; ++i) {
            float acc = (s.wheel_w[i] - prev_wheel_w_[i]) / dt;
            wheel_acc_f_[i] += (acc - wheel_acc_f_[i]) * Clamp(dt / 0.5f, 0.0f, 1.0f);
            float expect = prev_cmd_[i];
            // available torque falls with speed (back-EMF) when the command would spin the wheel faster
            if (expect * s.wheel_w[i] > 0) expect *= std::fmax(0.0f, 1.0f - std::fabs(s.wheel_w[i]) / wmax);
            bool active = std::fabs(expect) > 0.25f * p.wheel_tq_max && std::fabs(s.wheel_w[i]) < 0.9f * wmax;
            bool responds = std::fabs(wheel_acc_f_[i] * p.wheel_inertia) > 0.25f * std::fabs(expect);
            if (active && !responds) { if (wheel_stuck_n_[i] < 100000) ++wheel_stuck_n_[i]; } else wheel_stuck_n_[i] = 0;
            if (wheel_stuck_n_[i] > 150 && !(wheel_bad_ & (1u << i))) {   // 3 s of no response
                wheel_bad_ |= (1u << i);
                Raise(kFaultWheelStuck, i, expect);
            }
        }
        prev_cmd_ = torque_cmd;
        // --- attitude error (only meaningful once the reference has converged)
        if (IsOps(mode) && ekf.initialized && att_err_deg > 12.0f) att_err_s_ += dt; else att_err_s_ = 0;
        if (att_err_s_ > 20.0f) Raise(kFaultAttErr, 0, att_err_deg);
        else if (att_err_s_ == 0.0f && att_err_deg < 5.0f) Clear(kFaultAttErr);
        // --- GPS
        if (s.flags & kSensGpsValid) Clear(kFaultGpsLost);
        else if (time_s_ - last_gps_s_ > 10.0f && time_s_ > 10.0f) Raise(kFaultGpsLost, 0, 0);
        // --- loop overrun
        if (loop_us > 15000) Raise(kFaultLoopOverrun, 0, static_cast<float>(loop_us));
        else if (loop_us < 8000) Clear(kFaultLoopOverrun);
        // --- uplink security / link quality
        int recent_auth = 0, recent_crc = 0;
        for (int i = 0; i < 8; ++i) {
            if (auth_times_[i] && now_ms - auth_times_[i] < 10000) ++recent_auth;
            if (crc_times_[i] && now_ms - crc_times_[i] < 5000) ++recent_crc;
        }
        if (recent_auth >= 3) Raise(kFaultAuthBurst, 0, static_cast<float>(recent_auth)); else if (recent_auth == 0) Clear(kFaultAuthBurst);
        if (recent_crc >= 6) Raise(kFaultCrcBurst, 0, static_cast<float>(recent_crc)); else if (recent_crc == 0) Clear(kFaultCrcBurst);
        if (faults_active & kFaultSensTimeout) OnSensorResumed();
    }
    void NoteAuthFailure(uint32_t now_ms) { auth_times_[auth_idx_++ % 8] = now_ms ? now_ms : 1; }
    void ResetFilter() {
        ekf.initialized = false;
        st_locked_ = false;
        ref_valid_ = false;
        goal_valid_ = false;
        st_reject_run_ = 0;
        PushEvent(kSevWarn, kEvEkfReset, 0, 0);
    }

    // ------------------------------------------------------------------ command execution
    CmdResult Execute(const CommandMsg& c) {
        Reader r(c.payload, c.len);
        switch (c.id) {
            case kCmdNoop: return kResOk;
            case kCmdSetMode: {
                uint8_t m = r.U8();
                if (!r.ok || m < kModeSafe || m > kModeTrack) return kResBadArg;
                if (IsOps(m)) {
                    if (faults_active & kCriticalMask) return kResRejectedState;
                    ops_mode_ = m;
                    if (mode == kModeSafe) { safe_clear_s_ = 0; }
                    EnterMode(ekf.initialized ? static_cast<Mode>(m) : kModeDetumble);
                } else {
                    if (m == kModeSafe) { prev_ops_ = IsOps(mode) ? static_cast<uint8_t>(mode) : ops_mode_; }
                    EnterMode(static_cast<Mode>(m));
                }
                return kResOk;
            }
            case kCmdPointInertial: {
                Quatf q = r.Quat();
                if (!r.ok || !Finite(q) || Norm(q) < 0.5f || Norm(q) > 1.5f) return kResBadArg;
                if (faults_active & kCriticalMask) return kResRejectedState;
                q_target_ = Normalized(q);
                ops_mode_ = kModeInertial;
                EnterMode(ekf.initialized ? kModeInertial : kModeDetumble);
                return kResOk;
            }
            case kCmdSetController: {
                uint8_t t = r.U8();
                if (!r.ok || t > kCtrlLqr) return kResBadArg;
                p.ctrl = t; int_err_ = Vec3f();
                return kResOk;
            }
            case kCmdSetPidGains: {
                float kp = r.F32(), ki = r.F32(), kd = r.F32();
                if (!r.ok || !(kp > 0 && kp < 5) || !(ki >= 0 && ki < 0.5f) || !(kd > 0 && kd < 10)) return kResBadArg;
                p.kp = kp; p.ki = ki; p.kd = kd;
                return kResOk;
            }
            case kCmdSetLqr: {
                float qa = r.F32(), qr = r.F32(), rr = r.F32();
                if (!r.ok || !(qa > 0 && qa < 1e7f) || !(qr >= 0 && qr < 1e7f) || !(rr > 1e-3f && rr < 1e9f)) return kResBadArg;
                p.lqr_q_ang = qa; p.lqr_q_rate = qr; p.lqr_r = rr;
                UpdateGains();
                return kResOk;
            }
            case kCmdSetTarget: {
                float lat = r.F32(), lon = r.F32(), alt = r.F32();
                if (!r.ok || std::fabs(lat) > 90.0f || std::fabs(lon) > 180.0f || alt < -500 || alt > 9000) return kResBadArg;
                tgt_lat_ = lat * float(kDeg2Rad); tgt_lon_ = lon * float(kDeg2Rad); tgt_alt_ = alt;
                return kResOk;
            }
            case kCmdSetSlewLimits: {
                float w = r.F32(), a = r.F32();
                if (!r.ok || !(w >= 0.01f && w <= 10.0f) || !(a >= 0.01f && a <= 10.0f)) return kResBadArg;
                p.slew_wmax = w * float(kDeg2Rad); p.slew_amax = a * float(kDeg2Rad);
                return kResOk;
            }
            case kCmdClearFaults: {
                uint32_t mask = r.U32();
                if (!r.ok) return kResBadArg;
                faults_latched &= ~mask;
                if (mask & (kFaultWheelStuck)) { wheel_bad_ = 0; for (auto& n : wheel_stuck_n_) n = 0; }
                if (mask & (kFaultStReject | kFaultStLost)) { st_failed_ = false; st_reject_run_ = 0; }
                faults_active &= ~(mask & ~(kFaultSensTimeout));   // active bits re-assert if the condition persists
                return kResOk;
            }
            case kCmdSetAutoRecover: { uint8_t v = r.U8(); if (!r.ok) return kResBadArg; auto_recover_ = v != 0; return kResOk; }
            case kCmdResetFilter: ResetFilter(); return kResOk;
            case kCmdSetSensorMask: {
                uint8_t m = r.U8();
                if (!r.ok || (m & ~kEnAll)) return kResBadArg;
                sensor_mask = m;
                PushEvent(kSevInfo, kEvSensorMask, m, 0);
                return kResOk;
            }
            case kCmdMomentumDump: { uint8_t v = r.U8(); if (!r.ok || v > 2) return kResBadArg; manual_dump_ = v; if (v == 0) { manual_dump_ = 0; } return kResOk; }
            case kCmdSetEkfNoise: {
                float arw = r.F32(), rrw = r.F32();
                if (!r.ok || !(arw > 1e-7f && arw < 1e-1f) || !(rrw > 1e-9f && rrw < 1e-2f)) return kResBadArg;
                p.ekf.gyro_arw = arw; p.ekf.gyro_rrw = rrw;
                return kResOk;
            }
            default: return kResUnknown;
        }
    }

    void PushEvent(Severity sev, EventCode code, int32_t arg, float value) {
        EventMsg e;
        e.t_ms = sim_t_ms_;
        e.severity = sev; e.code = code; e.arg = arg; e.value = value;
        events_[ev_head_] = e;
        ev_head_ = (ev_head_ + 1) % kEvCap;
        if (ev_head_ == ev_tail_) ev_tail_ = (ev_tail_ + 1) % kEvCap;  // drop oldest
    }

    // ---- state
    static constexpr int kEvCap = 32;
    EventMsg events_[kEvCap];
    int ev_head_ = 0, ev_tail_ = 0;
    mutable uint32_t tm_seq_ = 0;
    uint32_t boot_ms_ = 0, last_t_ms_ = 0, sim_t_ms_ = 0, last_sensor_now_ = 0, last_counter_ = 0;
    bool first_step_ = true, sens_timeout_ = false, gyro_ok_ = true, orbit_init_ = false, ephem_valid_ = false, goal_valid_ = false, ref_valid_ = false;
    bool st_locked_ = false;
    float init_time_s_ = 0;
    bool auto_recover_ = true, st_failed_ = false, bd_valid_ = false, gyro_was_ok_ = true;
    Vec3f bias_good_, wheel_hold_;
    bool hold_valid_ = false;
    int st_consec_reject_ = 0, st_shadow_ok_ = 0;
    float time_s_ = 0, timeout_s_ = 0, ephem_t_ = 0, last_gps_s_ = 0, last_st_valid_s_ = 0, last_st_accept_s_ = 0, last_sun_accept_s_ = 0, last_mag_accept_s_ = 0;
    float st_innov0_ = 0;
    bool st_growing_ = false;
    float detumble_t_ = 0, mag_next_t_ = 0, bias_save_t_ = 0, last_inflate_s_ = -10, st_reject_start_ = 0, rate_ok_s_ = 0, safe_clear_s_ = 0, stable_s_ = 0, att_err_s_ = 0, bd_t_ = 0;
    uint8_t ops_mode_ = kModeNadir, prev_ops_ = kModeNadir, manual_dump_ = 0;
    uint32_t wheel_bad_ = 0;
    int gyro_same_ = 0, st_reject_run_ = 0, st_accept_run_ = 0, sun_reject_run_ = 0, mag_reject_run_ = 0;
    int wheel_stuck_n_[3] = {0, 0, 0};
    Vec3f wheel_acc_f_, prev_wheel_w_, prev_cmd_, last_gyro_, w_fd_, w_goal_f_, int_err_, bd_hist_[5], bd_latest_, bdot_;
    float k1_[3] = {0, 0, 0}, k2_[3] = {0, 0, 0};
    Quatf q_target_;
    float tgt_lat_ = 0, tgt_lon_ = 0, tgt_alt_ = 0;
    Vec3d r_, v_;
    double jd_ = 0, gmst_ = 0;
    Vec3f sun_eci_ = Vec3f(1, 0, 0), m_eci_ = Vec3f(0, 0, -1);
    DipoleModel dipole_;
    uint32_t auth_times_[8] = {0}, crc_times_[8] = {0};
    int auth_idx_ = 0, crc_idx_ = 0;
};

}  // namespace sc
