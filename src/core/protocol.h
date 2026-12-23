// protocol.h - the wire protocol between the mission simulator / ground station (laptop) and the
// onboard flight computer (ESP32, or the in-process software-in-the-loop twin).
//
//   frame  = 0x00 | COBS( type:u8 | len:u8 | payload[len] | crc16:u16le ) | 0x00
//            (the leading delimiter flushes any line noise, e.g. ESP32 boot-ROM output, before a frame)
//   crc16  = CRC-16/CCITT-FALSE over type, len and payload
//
//   SENSOR    laptop -> FC     virtual sensor measurements          (50 Hz)
//   ACTUATOR  FC -> laptop     wheel torque / magnetorquer commands (reply to every SENSOR)
//   TELEM     FC -> ground     housekeeping + GNC telemetry         (10 Hz)
//   COMMAND   ground -> FC     authenticated telecommand            (counter + HMAC-SHA256/64)
//   ACK       FC -> ground     command disposition
//   EVENT     FC -> ground     fault / mode-change notifications
//
// All multi-byte values are little-endian; floats are IEEE-754 binary32 (double only for the epoch).
// Everything here is allocation-free and shared verbatim with the ESP32 firmware.
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "core/crc16.h"
#include "core/mathx.h"
#include "core/sha256.h"

namespace sc {

enum MsgType : uint8_t { kMsgSensor = 1, kMsgActuator = 2, kMsgTelemetry = 3, kMsgCommand = 4, kMsgAck = 5, kMsgEvent = 6 };

constexpr size_t kMaxPayload = 250;
constexpr size_t kMaxFrame = 2 + kMaxPayload + 2 + 4;  // leading delimiter + raw bytes + COBS overhead + trailing delimiter
constexpr size_t kAuthTagLen = 8;
constexpr size_t kCmdPayloadMax = 24;

// ----------------------------------------------------------------- Writer / Reader
struct Writer {
    uint8_t* p;
    size_t cap, len = 0;
    bool ok = true;
    Writer(uint8_t* buf, size_t c) : p(buf), cap(c) {}
    void Raw(const void* d, size_t n) {
        if (len + n > cap) { ok = false; return; }
        std::memcpy(p + len, d, n);
        len += n;
    }
    void U8(uint8_t v) { Raw(&v, 1); }
    void U16(uint16_t v) { Raw(&v, 2); }
    void U32(uint32_t v) { Raw(&v, 4); }
    void I32(int32_t v) { Raw(&v, 4); }
    void F32(float v) { Raw(&v, 4); }
    void F64(double v) { Raw(&v, 8); }
    void Vec(const Vec3f& v) { F32(v.x); F32(v.y); F32(v.z); }
    void Quat(const Quatf& q) { F32(q.w); F32(q.x); F32(q.y); F32(q.z); }
};
struct Reader {
    const uint8_t* p;
    size_t len, pos = 0;
    bool ok = true;
    Reader(const uint8_t* b, size_t n) : p(b), len(n) {}
    void Raw(void* d, size_t n) {
        if (pos + n > len) { ok = false; std::memset(d, 0, n); return; }
        std::memcpy(d, p + pos, n);
        pos += n;
    }
    uint8_t U8() { uint8_t v; Raw(&v, 1); return v; }
    uint16_t U16() { uint16_t v; Raw(&v, 2); return v; }
    uint32_t U32() { uint32_t v; Raw(&v, 4); return v; }
    int32_t I32() { int32_t v; Raw(&v, 4); return v; }
    float F32() { float v; Raw(&v, 4); return v; }
    double F64() { double v; Raw(&v, 8); return v; }
    Vec3f Vec() { float x = F32(), y = F32(), z = F32(); return {x, y, z}; }
    Quatf Quat() { float w = F32(), x = F32(), y = F32(), z = F32(); return {w, x, y, z}; }
};

// ----------------------------------------------------------------- enums shared by FSW and ground
enum Mode : uint8_t { kModeBoot = 0, kModeSafe = 1, kModeDetumble = 2, kModeSun = 3, kModeNadir = 4, kModeInertial = 5, kModeTrack = 6, kModeCount = 7 };
enum CtrlType : uint8_t { kCtrlPid = 0, kCtrlLqr = 1 };

enum SensorFlags : uint8_t { kSensSunValid = 1, kSensStValid = 2, kSensGpsValid = 4, kSensMagValid = 8, kSensGyroValid = 16 };
enum SensorEnable : uint8_t { kEnGyro = 1, kEnStarTracker = 2, kEnSun = 4, kEnMag = 8, kEnAll = 15 };
enum TelemFlags : uint8_t { kTfSlewing = 1, kTfEkfInit = 2, kTfAutoRecover = 4, kTfMomDump = 8, kTfUsedSt = 16, kTfUsedSun = 32, kTfUsedMag = 64, kTfEclipse = 128 };

// Fault bits (active = condition present now, latched = occurred since last clear)
enum FaultBit : uint32_t {
    kFaultGyroRange = 1u << 0, kFaultGyroStuck = 1u << 1, kFaultGyroBias = 1u << 2, kFaultStReject = 1u << 3, kFaultStLost = 1u << 4,
    kFaultSunReject = 1u << 5, kFaultMagReject = 1u << 6, kFaultWheelSat = 1u << 7, kFaultWheelStuck = 1u << 8, kFaultAttErr = 1u << 9,
    kFaultSensTimeout = 1u << 10, kFaultEkfDiverged = 1u << 11, kFaultLoopOverrun = 1u << 12, kFaultAuthBurst = 1u << 13,
    kFaultGpsLost = 1u << 14, kFaultCrcBurst = 1u << 15, kFaultWheelOverspeed = 1u << 16,
};
constexpr int kFaultCount = 17;

enum CmdId : uint8_t {
    kCmdNoop = 0, kCmdSetMode = 1, kCmdPointInertial = 2, kCmdSetController = 3, kCmdSetPidGains = 4, kCmdSetLqr = 5, kCmdSetTarget = 6,
    kCmdSetSlewLimits = 7, kCmdClearFaults = 8, kCmdSetAutoRecover = 9, kCmdResetFilter = 10, kCmdSetSensorMask = 11, kCmdMomentumDump = 12,
    kCmdSetEkfNoise = 13, kCmdCount
};
enum CmdResult : uint8_t { kResOk = 0, kResBadAuth = 1, kResReplay = 2, kResBadArg = 3, kResRejectedState = 4, kResUnknown = 5, kResMalformed = 6 };

enum EventCode : uint8_t {
    kEvBoot = 1, kEvModeChange = 2, kEvFaultRaised = 3, kEvFaultCleared = 4, kEvAuthReject = 5, kEvReplayReject = 6, kEvCommandOk = 7,
    kEvEkfInit = 8, kEvEkfReset = 9, kEvSlewDone = 10, kEvSafeEntered = 11, kEvRecovered = 12, kEvStOutlier = 13, kEvMomDumpStart = 14, kEvMomDumpEnd = 15,
    kEvLinkLost = 16, kEvLinkRestored = 17, kEvSensorMask = 18,
};
enum Severity : uint8_t { kSevInfo = 0, kSevWarn = 1, kSevCrit = 2 };

// ----------------------------------------------------------------- messages
struct SensorMsg {
    uint32_t seq = 0, t_ms = 0;
    double jd = 0;           // UTC Julian date (from the on-board clock / GPS time tag)
    Vec3f gyro;              // rad/s, body
    Vec3f mag;               // microtesla, body
    Vec3f sun;               // unit vector, body
    uint8_t flags = 0;
    Quatf st;                // star-tracker attitude, body->inertial
    Vec3f wheel_w;           // wheel speeds, rad/s
    Vec3f pos, vel;          // GPS, ECI, m and m/s
    static constexpr uint8_t kType = kMsgSensor;
    void Pack(Writer& w) const {
        w.U32(seq); w.U32(t_ms); w.F64(jd); w.Vec(gyro); w.Vec(mag); w.Vec(sun); w.U8(flags); w.Quat(st); w.Vec(wheel_w); w.Vec(pos); w.Vec(vel);
    }
    bool Unpack(Reader& r) {
        seq = r.U32(); t_ms = r.U32(); jd = r.F64(); gyro = r.Vec(); mag = r.Vec(); sun = r.Vec(); flags = r.U8(); st = r.Quat(); wheel_w = r.Vec();
        pos = r.Vec(); vel = r.Vec();
        return r.ok;
    }
};

struct ActuatorMsg {
    uint32_t seq = 0;        // echoes SensorMsg::seq (lets the simulator measure round-trip latency)
    uint32_t exec_us = 0;    // flight-software step execution time
    Vec3f wheel_tq;          // N m, commanded motor torque on each reaction wheel
    Vec3f mtq;               // A m^2, commanded magnetorquer dipole (body)
    uint8_t mode = 0, flags = 0;
    static constexpr uint8_t kType = kMsgActuator;
    void Pack(Writer& w) const { w.U32(seq); w.U32(exec_us); w.Vec(wheel_tq); w.Vec(mtq); w.U8(mode); w.U8(flags); }
    bool Unpack(Reader& r) { seq = r.U32(); exec_us = r.U32(); wheel_tq = r.Vec(); mtq = r.Vec(); mode = r.U8(); flags = r.U8(); return r.ok; }
};

struct TelemetryMsg {
    uint32_t seq = 0, uptime_ms = 0, sim_t_ms = 0;
    uint8_t mode = 0, ctrl = 0, flags = 0, sensor_mask = kEnAll;
    uint32_t faults_active = 0, faults_latched = 0;
    Quatf q_est, q_ref;
    Vec3f w_est, bias, w_ref;
    float att_err_deg = 0, rate_err_dps = 0;
    Vec3f wheel_w, wheel_tq, mtq;
    Vec3f sigma_deg;         // EKF 1-sigma attitude uncertainty per axis
    float bias_sigma_dps = 0;
    float innov_st_deg = 0, innov_sun_deg = 0, innov_mag_deg = 0;
    uint16_t loop_us = 0, loop_us_max = 0, cpu_permille = 0;
    uint32_t heap_free = 0;
    uint16_t cmd_ok = 0, cmd_auth_fail = 0, cmd_replay = 0, cmd_bad = 0;
    uint16_t sens_rx = 0, rx_crc_err = 0, sens_missed = 0;
    static constexpr uint8_t kType = kMsgTelemetry;
    void Pack(Writer& w) const {
        w.U32(seq); w.U32(uptime_ms); w.U32(sim_t_ms); w.U8(mode); w.U8(ctrl); w.U8(flags); w.U8(sensor_mask); w.U32(faults_active); w.U32(faults_latched);
        w.Quat(q_est); w.Quat(q_ref); w.Vec(w_est); w.Vec(bias); w.Vec(w_ref); w.F32(att_err_deg); w.F32(rate_err_dps);
        w.Vec(wheel_w); w.Vec(wheel_tq); w.Vec(mtq); w.Vec(sigma_deg); w.F32(bias_sigma_dps);
        w.F32(innov_st_deg); w.F32(innov_sun_deg); w.F32(innov_mag_deg);
        w.U16(loop_us); w.U16(loop_us_max); w.U16(cpu_permille); w.U32(heap_free);
        w.U16(cmd_ok); w.U16(cmd_auth_fail); w.U16(cmd_replay); w.U16(cmd_bad); w.U16(sens_rx); w.U16(rx_crc_err); w.U16(sens_missed);
    }
    bool Unpack(Reader& r) {
        seq = r.U32(); uptime_ms = r.U32(); sim_t_ms = r.U32(); mode = r.U8(); ctrl = r.U8(); flags = r.U8(); sensor_mask = r.U8();
        faults_active = r.U32(); faults_latched = r.U32();
        q_est = r.Quat(); q_ref = r.Quat(); w_est = r.Vec(); bias = r.Vec(); w_ref = r.Vec(); att_err_deg = r.F32(); rate_err_dps = r.F32();
        wheel_w = r.Vec(); wheel_tq = r.Vec(); mtq = r.Vec(); sigma_deg = r.Vec(); bias_sigma_dps = r.F32();
        innov_st_deg = r.F32(); innov_sun_deg = r.F32(); innov_mag_deg = r.F32();
        loop_us = r.U16(); loop_us_max = r.U16(); cpu_permille = r.U16(); heap_free = r.U32();
        cmd_ok = r.U16(); cmd_auth_fail = r.U16(); cmd_replay = r.U16(); cmd_bad = r.U16(); sens_rx = r.U16(); rx_crc_err = r.U16(); sens_missed = r.U16();
        return r.ok;
    }
};

struct CommandMsg {
    uint32_t counter = 0;    // strictly increasing; replays are rejected
    uint8_t id = 0, len = 0;
    uint8_t payload[kCmdPayloadMax] = {0};
    uint8_t tag[kAuthTagLen] = {0};
    static constexpr uint8_t kType = kMsgCommand;
    void Pack(Writer& w) const { w.U32(counter); w.U8(id); w.U8(len); w.Raw(payload, len); w.Raw(tag, kAuthTagLen); }
    bool Unpack(Reader& r) {
        counter = r.U32(); id = r.U8(); len = r.U8();
        if (len > kCmdPayloadMax) return false;
        r.Raw(payload, len);
        r.Raw(tag, kAuthTagLen);
        return r.ok;
    }
    // tag = HMAC-SHA256(key, type | counter | id | len | payload)[0..8)
    void ComputeTag(const uint8_t* key, size_t key_len, uint8_t out[kAuthTagLen]) const {
        uint8_t buf[1 + 4 + 2 + kCmdPayloadMax];
        Writer w(buf, sizeof(buf));
        w.U8(kType); w.U32(counter); w.U8(id); w.U8(len); w.Raw(payload, len);
        uint8_t mac[32];
        HmacSha256(key, key_len, buf, w.len, mac);
        std::memcpy(out, mac, kAuthTagLen);
    }
    void Sign(const uint8_t* key, size_t key_len) { ComputeTag(key, key_len, tag); }
    bool Verify(const uint8_t* key, size_t key_len) const {
        uint8_t expect[kAuthTagLen];
        ComputeTag(key, key_len, expect);
        return ConstTimeEqual(expect, tag, kAuthTagLen);
    }
};

struct AckMsg {
    uint32_t counter = 0;
    uint8_t id = 0, result = 0;
    static constexpr uint8_t kType = kMsgAck;
    void Pack(Writer& w) const { w.U32(counter); w.U8(id); w.U8(result); }
    bool Unpack(Reader& r) { counter = r.U32(); id = r.U8(); result = r.U8(); return r.ok; }
};

struct EventMsg {
    uint32_t t_ms = 0;
    uint8_t severity = 0, code = 0;
    int32_t arg = 0;
    float value = 0;
    static constexpr uint8_t kType = kMsgEvent;
    void Pack(Writer& w) const { w.U32(t_ms); w.U8(severity); w.U8(code); w.I32(arg); w.F32(value); }
    bool Unpack(Reader& r) { t_ms = r.U32(); severity = r.U8(); code = r.U8(); arg = r.I32(); value = r.F32(); return r.ok; }
};

// ----------------------------------------------------------------- COBS + framing
inline size_t CobsEncode(const uint8_t* in, size_t n, uint8_t* out) {
    size_t read = 0, write = 1, code_at = 0;
    uint8_t code = 1;
    while (read < n) {
        if (in[read] == 0) {
            out[code_at] = code; code = 1; code_at = write++; ++read;
        } else {
            out[write++] = in[read++]; ++code;
            if (code == 0xFF) { out[code_at] = code; code = 1; code_at = write++; }
        }
    }
    out[code_at] = code;
    return write;
}
inline size_t CobsDecode(const uint8_t* in, size_t n, uint8_t* out) {
    size_t read = 0, write = 0;
    while (read < n) {
        uint8_t code = in[read++];
        if (code == 0) return 0;
        for (uint8_t i = 1; i < code; ++i) {
            if (read >= n) return 0;
            out[write++] = in[read++];
        }
        if (code != 0xFF && read < n) out[write++] = 0;
    }
    return write;
}

// Builds a complete frame (including the trailing 0x00). Returns the frame length, 0 on error.
inline size_t BuildFrame(uint8_t type, const uint8_t* payload, size_t n, uint8_t* out, size_t cap) {
    if (n > kMaxPayload || cap < kMaxFrame) return 0;
    uint8_t raw[2 + kMaxPayload + 2];
    raw[0] = type;
    raw[1] = static_cast<uint8_t>(n);
    if (n) std::memcpy(raw + 2, payload, n);
    uint16_t crc = Crc16(raw, 2 + n);
    raw[2 + n] = static_cast<uint8_t>(crc & 0xFF);
    raw[3 + n] = static_cast<uint8_t>(crc >> 8);
    out[0] = 0;
    size_t e = 1 + CobsEncode(raw, 4 + n, out + 1);
    out[e++] = 0;
    return e;
}
template <class Msg> inline size_t EncodeMsg(const Msg& m, uint8_t* out, size_t cap) {
    uint8_t buf[kMaxPayload];
    Writer w(buf, sizeof(buf));
    m.Pack(w);
    if (!w.ok) return 0;
    return BuildFrame(Msg::kType, buf, w.len, out, cap);
}

struct ParserStats { uint32_t frames_ok = 0, crc_errors = 0, malformed = 0, overflows = 0, bytes = 0; };

// Byte-at-a-time frame parser. Feed it whatever the serial port returns; the callback fires once
// per intact frame. Corrupt frames are counted and dropped; the stream resynchronises at the next 0x00.
class FrameParser {
public:
    using Handler = void (*)(void* user, uint8_t type, const uint8_t* payload, size_t len);
    FrameParser(Handler h, void* user) : handler_(h), user_(user) {}
    void Feed(const uint8_t* d, size_t n) {
        for (size_t i = 0; i < n; ++i) Byte(d[i]);
    }
    const ParserStats& stats() const { return stats_; }
    void ResetStats() { stats_ = ParserStats(); }

private:
    void Byte(uint8_t b) {
        ++stats_.bytes;
        if (b != 0) {
            if (fill_ < sizeof(buf_)) buf_[fill_++] = b;
            else { overflow_ = true; }
            return;
        }
        if (fill_ == 0 && !overflow_) return;  // empty frame / repeated delimiters
        if (overflow_) { ++stats_.overflows; fill_ = 0; overflow_ = false; return; }
        uint8_t raw[sizeof(buf_)];
        size_t n = CobsDecode(buf_, fill_, raw);
        fill_ = 0;
        if (n < 4) { ++stats_.malformed; return; }
        uint16_t crc = Crc16(raw, n - 2);
        uint16_t got = static_cast<uint16_t>(raw[n - 2] | (raw[n - 1] << 8));
        if (crc != got) { ++stats_.crc_errors; return; }
        if (raw[1] != n - 4) { ++stats_.malformed; return; }
        ++stats_.frames_ok;
        if (handler_) handler_(user_, raw[0], raw + 2, raw[1]);
    }
    Handler handler_;
    void* user_;
    uint8_t buf_[kMaxFrame + 8];
    size_t fill_ = 0;
    bool overflow_ = false;
    ParserStats stats_;
};

}  // namespace sc
