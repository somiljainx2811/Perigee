// Robustness / fuzz test of the flight computer's input handling. The node must never crash, and every
// actuator command it emits must stay finite and within hardware limits, no matter what arrives on the wire.
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include "core/flight_node.h"
#include "sim/world.h"

using namespace sc;
static int g_bad = 0;
static uint64_t g_act = 0, g_frames = 0;
static FswParams g_params;

struct Sink { FrameParser parser{&Sink::OnFrame, nullptr}; Sink() : parser(&Sink::OnFrame, this) {} 
    static void OnFrame(void*, uint8_t, const uint8_t*, size_t) {} };

static void CheckActuator(const ActuatorMsg& a) {
    ++g_act;
    bool ok = Finite(a.wheel_tq) && Finite(a.mtq);
    for (int i = 0; i < 3; ++i) ok = ok && std::fabs(a.wheel_tq[i]) <= g_params.wheel_tq_max * 1.001f && std::fabs(a.mtq[i]) <= g_params.mtq_max * 1.001f;
    if (!ok) { if (g_bad < 5) std::printf("  BAD actuator: tq %g %g %g mtq %g %g %g mode %d\n", a.wheel_tq.x, a.wheel_tq.y, a.wheel_tq.z, a.mtq.x, a.mtq.y, a.mtq.z, a.mode); ++g_bad; }
}
static void OnOut(void* user, uint8_t type, const uint8_t* p, size_t n) {
    ++g_frames;
    if (type == kMsgActuator) { Reader r(p, n); ActuatorMsg a; if (a.Unpack(r)) CheckActuator(a); }
    (void)user;
}
static FrameParser* g_out = nullptr;
static void Tx(void*, const uint8_t* d, size_t n) { g_out->Feed(d, n); }

static sim::Rng rng(12345);
static float Evil() {
    switch (rng.Next() % 12) {
        case 0: return std::numeric_limits<float>::quiet_NaN();
        case 1: return std::numeric_limits<float>::infinity();
        case 2: return -std::numeric_limits<float>::infinity();
        case 3: return 1e30f;
        case 4: return -1e30f;
        case 5: return 0.0f;
        case 6: return 1e-30f;
        case 7: return static_cast<float>(rng.Gauss() * 1e7);
        default: return static_cast<float>(rng.Gauss());
    }
}
static Vec3f V(float scale = 1) { return {Evil() * scale, Evil() * scale, Evil() * scale}; }

int main() {
    FrameParser out(&OnOut, nullptr);
    g_out = &out;
    FlightNode* node = new FlightNode(&Tx, nullptr);
    node->Begin(g_params, 0, nullptr);
    uint8_t buf[kMaxFrame];
    uint32_t t_ms = 0, seq = 0;
    sim::World w; w.Reset(1);
    auto send = [&](const SensorMsg& s) { size_t n = EncodeMsg(s, buf, sizeof buf); node->OnBytes(buf, n, t_ms); };
    auto honest = [&]() { SensorMsg s = w.Sense(seq++); s.t_ms = t_ms; return s; };

    // 1) raw garbage
    for (int i = 0; i < 400000; ++i) { uint8_t b = static_cast<uint8_t>(rng.Next()); node->OnBytes(&b, 1, t_ms); }
    // 2) healthy start so the filter initialises, then adversarial sensor frames mixed with honest ones
    for (int i = 0; i < 3000; ++i) { t_ms += 20; w.Step({}, 0.02); send(honest()); node->Poll(t_ms); }
    for (int i = 0; i < 150000; ++i) {
        t_ms += 20; w.Step({}, 0.02);
        SensorMsg s = honest();
        int kind = static_cast<int>(rng.Next() % 10);
        if (kind == 0) s.gyro = V();
        else if (kind == 1) s.mag = V(50);
        else if (kind == 2) s.sun = V();
        else if (kind == 3) s.st = {Evil(), Evil(), Evil(), Evil()};
        else if (kind == 4) s.pos = V(1e6), s.vel = V(1e3);
        else if (kind == 5) s.wheel_w = V(1000);
        else if (kind == 6) s.jd = static_cast<double>(Evil());
        else if (kind == 7) s.flags = static_cast<uint8_t>(rng.Next());
        else if (kind == 8) s.t_ms = static_cast<uint32_t>(rng.Next());
        send(s);
        if (kind == 8) t_ms = s.t_ms;
        if (i % 7 == 0) node->Poll(t_ms + static_cast<uint32_t>(rng.Next() % 600));
    }
    // 3) hostile commands: valid signature (so they execute) and invalid ones, random ids / lengths / payloads
    for (int i = 0; i < 60000; ++i) {
        CommandMsg c;
        c.counter = static_cast<uint32_t>(rng.Next() % 8 == 0 ? rng.Next() : node->fsw.last_counter() + 1);
        c.id = static_cast<uint8_t>(rng.Next() % 24);
        c.len = static_cast<uint8_t>(rng.Next() % (kCmdPayloadMax + 1));
        Writer wr(c.payload, kCmdPayloadMax);
        for (int k = 0; k < 6 && wr.len + 4 <= c.len; ++k) wr.F32(Evil());
        if (rng.Next() % 4) c.Sign(g_params.key, sizeof g_params.key);
        size_t n = EncodeMsg(c, buf, sizeof buf);
        node->OnBytes(buf, n, t_ms);
        if (i % 3 == 0) { t_ms += 20; w.Step({}, 0.02); send(honest()); }
    }
    // 4) truncated and bit-flipped frames
    for (int i = 0; i < 100000; ++i) {
        SensorMsg s = honest();
        size_t n = EncodeMsg(s, buf, sizeof buf);
        if (rng.Next() % 2) n = 1 + rng.Next() % n;
        else buf[1 + rng.Next() % (n - 2)] ^= static_cast<uint8_t>(1u << (rng.Next() % 8));
        node->OnBytes(buf, n, t_ms);
        t_ms += 20; w.Step({}, 0.02);
    }
    // 5) the node must still work: a clean run of sensor frames recovers to sane outputs
    for (int i = 0; i < 4000; ++i) { t_ms += 20; w.Step({}, 0.02); send(honest()); }
    auto st = node->rx_stats();
    std::printf("fuzz: %llu actuator replies checked, %llu frames out, rx ok %u crc %u malformed %u overflow %u\n", (unsigned long long)g_act, (unsigned long long)g_frames, st.frames_ok, st.crc_errors, st.malformed, st.overflows);
    std::printf("%s (%d bad actuator commands)\n", g_bad ? "FUZZ FAILED" : "fuzz test passed", g_bad);
    delete node;
    return g_bad ? 1 : 0;
}
