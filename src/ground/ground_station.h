// ground_station.h - everything the operators' side knows: decoded telemetry, channel history
// for plotting, the event / fault log, authenticated command generation and the mission plan.
#pragma once
#include <cstdio>
#include <string>
#include <vector>

#include "core/fsw.h"
#include "core/protocol.h"
#include "sim/world.h"

namespace sc::ground {

// ----------------------------------------------------------------- names
inline const char* ModeName(int m) {
    static const char* n[kModeCount] = {"BOOT", "SAFE", "DETUMBLE", "SUN POINT", "NADIR", "INERTIAL", "TRACK"};
    return m >= 0 && m < kModeCount ? n[m] : "?";
}
inline const char* FaultName(int bit) {
    static const char* n[kFaultCount] = {"Gyro out of range", "Gyro stuck", "Gyro bias excessive", "Star tracker rejected", "Star tracker lost",
        "Sun sensor rejected", "Magnetometer rejected", "Wheel saturation", "Wheel not responding", "Attitude error large", "Sensor stream timeout",
        "EKF diverged", "Loop overrun", "Auth failure burst", "GPS lost", "CRC error burst", "Wheel overspeed"};
    return bit >= 0 && bit < kFaultCount ? n[bit] : "?";
}
inline const char* CmdName(int id) {
    static const char* n[kCmdCount] = {"NOOP", "SET_MODE", "POINT_INERTIAL", "SET_CONTROLLER", "SET_PID_GAINS", "SET_LQR", "SET_TARGET", "SET_SLEW_LIMITS",
        "CLEAR_FAULTS", "SET_AUTO_RECOVER", "RESET_FILTER", "SET_SENSOR_MASK", "MOMENTUM_DUMP", "SET_EKF_NOISE"};
    return id >= 0 && id < kCmdCount ? n[id] : "?";
}
inline const char* ResultName(int r) {
    static const char* n[] = {"OK", "AUTH FAILED", "REPLAY REJECTED", "BAD ARGUMENT", "REJECTED (STATE)", "UNKNOWN COMMAND", "MALFORMED"};
    return r >= 0 && r < 7 ? n[r] : "?";
}
inline std::string EventText(const EventMsg& e) {
    char b[160];
    switch (e.code) {
        case kEvBoot: return "Flight computer booted";
        case kEvModeChange: std::snprintf(b, sizeof b, "Mode %s -> %s", ModeName((e.arg >> 8) & 0xFF), ModeName(e.arg & 0xFF)); return b;
        case kEvFaultRaised: std::snprintf(b, sizeof b, "FAULT: %s (%.3g)", FaultName(e.arg & 0xFF), e.value); return b;
        case kEvFaultCleared: std::snprintf(b, sizeof b, "Fault cleared: %s", FaultName(e.arg & 0xFF)); return b;
        case kEvAuthReject: std::snprintf(b, sizeof b, "SECURITY: command %s rejected - bad authentication tag", CmdName(e.arg)); return b;
        case kEvReplayReject: std::snprintf(b, sizeof b, "SECURITY: command %s rejected - replayed counter %.0f", CmdName(e.arg), e.value); return b;
        case kEvCommandOk: std::snprintf(b, sizeof b, "Command %s executed", CmdName(e.arg)); return b;
        case kEvEkfInit: return "Attitude filter initialised";
        case kEvEkfReset: return "Attitude filter reset";
        case kEvSlewDone: return "Slew complete";
        case kEvSafeEntered: std::snprintf(b, sizeof b, "SAFE MODE entered (cause mask 0x%X)", static_cast<unsigned>(e.arg)); return b;
        case kEvRecovered: std::snprintf(b, sizeof b, "Autonomous recovery after %.0f s fault-free", e.value); return b;
        case kEvStOutlier: std::snprintf(b, sizeof b, "Star tracker outlier (%.2f deg innovation)", e.value); return b;
        case kEvMomDumpStart: std::snprintf(b, sizeof b, "Momentum dump started (wheel at %.0f%%)", e.value * 100); return b;
        case kEvMomDumpEnd: return "Momentum dump finished";
        case kEvSensorMask: std::snprintf(b, sizeof b, "Sensor mask / failure declared (0x%X)", static_cast<unsigned>(e.arg)); return b;
        default: std::snprintf(b, sizeof b, "Event %d", e.code); return b;
    }
}

// ----------------------------------------------------------------- channels
struct Ring {
    std::vector<float> t, v;
    size_t head = 0, count = 0;
    explicit Ring(size_t cap = 0) : t(cap), v(cap) {}
    size_t cap() const { return t.size(); }
    void Push(float tt, float vv) {
        if (!cap()) return;
        t[head] = tt; v[head] = vv;
        head = (head + 1) % cap();
        if (count < cap()) ++count;
    }
    size_t size() const { return count; }
    float T(size_t i) const { return t[(head + cap() - count + i) % cap()]; }
    float V(size_t i) const { return v[(head + cap() - count + i) % cap()]; }
    void Clear() { head = count = 0; }
};

enum Ch {
    C_ATT_ERR, C_RATE_ERR, C_EST_ERR, C_TRUE_ERR,
    C_ROLL, C_PITCH, C_YAW,
    C_WX, C_WY, C_WZ, C_TWX, C_TWY, C_TWZ,
    C_BX, C_BY, C_BZ, C_BERRX, C_BERRY, C_BERRZ,
    C_RWX, C_RWY, C_RWZ, C_TQX, C_TQY, C_TQZ, C_HW,
    C_MX, C_MY, C_MZ,
    C_SIGX, C_SIGY, C_SIGZ, C_INN_ST, C_INN_SUN, C_INN_MAG,
    C_LOOP_US, C_CPU, C_MODE, C_NFAULT,
    C_ALT, C_LAT, C_LON, C_ECLIPSE, C_BMAG, C_HTOT,
    C_COUNT
};
struct ChInfo { const char* name; const char* unit; const char* group; };
inline const ChInfo& ChannelInfo(int c) {
    static const ChInfo t[C_COUNT] = {
        {"Pointing error (est vs ref)", "deg", "Attitude"}, {"Rate error", "deg/s", "Attitude"}, {"Estimation error (est vs truth)", "deg", "Truth"},
        {"Pointing error (truth vs ref)", "deg", "Truth"},
        {"Roll", "deg", "Attitude"}, {"Pitch", "deg", "Attitude"}, {"Yaw", "deg", "Attitude"},
        {"Rate X (est)", "deg/s", "Rates"}, {"Rate Y (est)", "deg/s", "Rates"}, {"Rate Z (est)", "deg/s", "Rates"},
        {"Rate X (truth)", "deg/s", "Truth"}, {"Rate Y (truth)", "deg/s", "Truth"}, {"Rate Z (truth)", "deg/s", "Truth"},
        {"Gyro bias X (est)", "deg/s", "Filter"}, {"Gyro bias Y (est)", "deg/s", "Filter"}, {"Gyro bias Z (est)", "deg/s", "Filter"},
        {"Gyro bias error X", "deg/s", "Truth"}, {"Gyro bias error Y", "deg/s", "Truth"}, {"Gyro bias error Z", "deg/s", "Truth"},
        {"Wheel X speed", "rpm", "Wheels"}, {"Wheel Y speed", "rpm", "Wheels"}, {"Wheel Z speed", "rpm", "Wheels"},
        {"Wheel X torque", "mN m", "Wheels"}, {"Wheel Y torque", "mN m", "Wheels"}, {"Wheel Z torque", "mN m", "Wheels"}, {"Wheel momentum |h|", "mN m s", "Wheels"},
        {"Magnetorquer X", "A m2", "Actuators"}, {"Magnetorquer Y", "A m2", "Actuators"}, {"Magnetorquer Z", "A m2", "Actuators"},
        {"Attitude sigma X", "deg", "Filter"}, {"Attitude sigma Y", "deg", "Filter"}, {"Attitude sigma Z", "deg", "Filter"},
        {"Star tracker innovation", "deg", "Filter"}, {"Sun sensor innovation", "deg", "Filter"}, {"Magnetometer innovation", "deg", "Filter"},
        {"FSW step time", "us", "Computer"}, {"CPU load", "%", "Computer"}, {"Mode", "", "Computer"}, {"Active faults", "", "Computer"},
        {"Altitude", "km", "Orbit"}, {"Latitude", "deg", "Orbit"}, {"Longitude", "deg", "Orbit"}, {"Eclipse", "", "Orbit"}, {"|B| field", "uT", "Orbit"},
        {"Total momentum |H|", "mN m s", "Truth"},
    };
    return t[c];
}
struct Rgb { float r, g, b; };
inline Rgb ChannelColor(int i) {
    static const Rgb c[10] = {{0.38f, 0.55f, 1.f}, {0.98f, 0.55f, 0.25f}, {0.30f, 0.85f, 0.55f}, {0.95f, 0.40f, 0.65f}, {0.95f, 0.80f, 0.25f},
                                {0.35f, 0.80f, 0.95f}, {0.70f, 0.50f, 0.98f}, {0.60f, 0.90f, 0.35f}, {0.95f, 0.45f, 0.40f}, {0.75f, 0.75f, 0.80f}};
    return c[i % 10];
}

// ----------------------------------------------------------------- command log, plan, log entries
struct LogEntry { double t; int sev; std::string text; bool security = false; int kind = 0; /*0 event, 1 command, 2 console*/ };
struct CmdRecord { uint32_t counter; uint8_t id; double t; int result = -1; std::string desc; bool forged = false; };

enum PlanKind { PK_MODE, PK_POINT_EULER, PK_TARGET_TRACK, PK_CONTROLLER, PK_FAULT_ON, PK_FAULT_OFF, PK_IMPULSE, PK_BLACKOUT, PK_CLEAR_FAULTS, PK_COUNT };
inline const char* PlanKindName(int k) {
    static const char* n[PK_COUNT] = {"Set mode", "Point (roll/pitch/yaw)", "Track ground target", "Set controller", "Inject fault", "Clear fault", "Impulse hit", "Link blackout", "Clear FSW faults"};
    return k >= 0 && k < PK_COUNT ? n[k] : "?";
}
struct PlanItem {
    double t = 60;
    int kind = PK_MODE;
    double a = 0, b = 0, c = 0;   // parameters (meaning depends on kind)
    bool done = false;
};

class GroundStation {
public:
    std::vector<Ring> ch;
    TelemetryMsg tm;
    bool have_tm = false;
    double last_tm_time = -1;
    std::vector<LogEntry> log;
    std::vector<CmdRecord> cmds;
    std::vector<PlanItem> plan;
    uint8_t key[32];
    uint32_t counter = 0;
    uint32_t tm_count = 0;
    sim::GroundSite site{"Svalbard", 78.23, 15.39, 450, 5};

    GroundStation() { Reset(); std::memcpy(key, FswParams().key, 32); }
    void Reset() {
        ch.assign(C_COUNT, Ring(30000));
        have_tm = false; last_tm_time = -1; log.clear(); cmds.clear(); tm_count = 0;
        for (auto& p : plan) p.done = false;
    }
    void AddLog(double t, int sev, const std::string& s, bool sec = false, int kind = 0) {
        log.push_back({t, sev, s, sec, kind});
        if (log.size() > 4000) log.erase(log.begin(), log.begin() + 500);
    }
    void Put(int c, double t, double v) { ch[c].Push(static_cast<float>(t), static_cast<float>(v)); }

    void OnTelemetry(const TelemetryMsg& m, double t, const sim::Truth* truth, const Quatd* /*unused*/ = nullptr) {
        tm = m; have_tm = true; last_tm_time = t; ++tm_count;
        const double r2d = kRad2Deg;
        Vec3d eul = ToEulerZYX(m.q_est.as<double>()) * r2d;
        Put(C_ATT_ERR, t, m.att_err_deg); Put(C_RATE_ERR, t, m.rate_err_dps);
        Put(C_ROLL, t, eul.x); Put(C_PITCH, t, eul.y); Put(C_YAW, t, eul.z);
        Put(C_WX, t, m.w_est.x * r2d); Put(C_WY, t, m.w_est.y * r2d); Put(C_WZ, t, m.w_est.z * r2d);
        Put(C_BX, t, m.bias.x * r2d); Put(C_BY, t, m.bias.y * r2d); Put(C_BZ, t, m.bias.z * r2d);
        const double rpm = 60.0 / (2 * kPiT<double>);
        Put(C_RWX, t, m.wheel_w.x * rpm); Put(C_RWY, t, m.wheel_w.y * rpm); Put(C_RWZ, t, m.wheel_w.z * rpm);
        Put(C_TQX, t, m.wheel_tq.x * 1e3); Put(C_TQY, t, m.wheel_tq.y * 1e3); Put(C_TQZ, t, m.wheel_tq.z * 1e3);
        Put(C_HW, t, Norm(m.wheel_w) * 5e-5 * 1e3);
        Put(C_MX, t, m.mtq.x); Put(C_MY, t, m.mtq.y); Put(C_MZ, t, m.mtq.z);
        Put(C_SIGX, t, m.sigma_deg.x); Put(C_SIGY, t, m.sigma_deg.y); Put(C_SIGZ, t, m.sigma_deg.z);
        Put(C_INN_ST, t, m.innov_st_deg); Put(C_INN_SUN, t, m.innov_sun_deg); Put(C_INN_MAG, t, m.innov_mag_deg);
        Put(C_LOOP_US, t, m.loop_us); Put(C_CPU, t, m.cpu_permille / 10.0); Put(C_MODE, t, m.mode);
        int nf = 0; for (int i = 0; i < kFaultCount; ++i) if (m.faults_active & (1u << i)) ++nf;
        Put(C_NFAULT, t, nf);
        if (truth) {   // simulator ground truth: only available in simulation, used for validation plots
            bool init = m.flags & kTfEkfInit;
            if (init) {
                Put(C_EST_ERR, t, AngleBetween(m.q_est.as<double>(), truth->q) * r2d);
                Put(C_TRUE_ERR, t, AngleBetween(m.q_ref.as<double>(), truth->q) * r2d);
            }
            Put(C_TWX, t, truth->w.x * r2d); Put(C_TWY, t, truth->w.y * r2d); Put(C_TWZ, t, truth->w.z * r2d);
        }
    }
    void OnTruthOnly(double t, const sim::World& w, const TelemetryMsg* est) {
        const sim::Truth& s = w.truth;
        Put(C_ALT, t, (Norm(s.r) - kRadiusEarth) / 1e3);
        Put(C_LAT, t, s.geo.lat * kRad2Deg); Put(C_LON, t, s.geo.lon * kRad2Deg);
        Put(C_ECLIPSE, t, s.eclipse ? 1 : 0); Put(C_BMAG, t, Norm(s.b_eci) * 1e6);
        Put(C_HTOT, t, Norm(w.BodyMomentum()) * 1e3);
        if (est) {
            Vec3d bt = w.gyro_bias();
            Put(C_BERRX, t, (bt.x - est->bias.x) * kRad2Deg); Put(C_BERRY, t, (bt.y - est->bias.y) * kRad2Deg); Put(C_BERRZ, t, (bt.z - est->bias.z) * kRad2Deg);
        }
    }

    // ---- commands (all authenticated with the shared key)
    CommandMsg Build(uint8_t id, const Writer* payload) {
        CommandMsg c;
        c.counter = ++counter;
        c.id = id;
        if (payload) { c.len = static_cast<uint8_t>(payload->len); std::memcpy(c.payload, payload->p, payload->len); }
        c.Sign(key, sizeof(key));
        return c;
    }
};

}  // namespace sc::ground
