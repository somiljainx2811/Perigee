// Unit tests for the portable core: math, crypto, framing, orbit mechanics. No framework needed.
#include <cstdio>
#include <string>
#include "core/protocol.h"
#include "core/ephemeris.h"
#include "sim/orbit.h"
#include "sim/world.h"

using namespace sc;
static int g_fail = 0, g_n = 0;
#define CHECK(c, ...) do { ++g_n; if (!(c)) { ++g_fail; std::printf("  FAIL line %d: %s  ", __LINE__, #c); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
static std::string Hex(const uint8_t* d, size_t n) { std::string s; char b[3]; for (size_t i = 0; i < n; ++i) { std::snprintf(b, 3, "%02x", d[i]); s += b; } return s; }

static void TestMath() {
    std::puts("math");
    Quatd q = Normalized(Quatd(0.7, 0.2, -0.5, 0.3));
    Vec3d v(1, 2, 3);
    CHECK(Norm(Rotate(q, v) - Dcm(q) * v) < 1e-12, "rotate vs dcm");
    CHECK(Norm(RotateInv(q, Rotate(q, v)) - v) < 1e-12, "inverse");
    Quatd q2 = FromDcm(Dcm(q));
    CHECK(AngleBetween(q, q2) < 1e-9, "dcm roundtrip");
    Vec3d rv(0.3, -0.2, 0.5);
    CHECK(Norm(ToRotVec(FromRotVec(rv)) - rv) < 1e-12, "rotvec");
    Vec3d e = ToEulerZYX(FromEulerZYX(0.3, -0.4, 1.2));
    CHECK(std::fabs(e.x - 0.3) < 1e-12 && std::fabs(e.y + 0.4) < 1e-12 && std::fabs(e.z - 1.2) < 1e-12, "euler");
    // kinematics: integrating a constant body rate about z for pi/2 rotates x onto y
    Quatd qi;
    for (int i = 0; i < 100; ++i) qi = Integrate(qi, Vec3d(0, 0, kPiT<double> / 2), 0.01);
    CHECK(Norm(Rotate(qi, Vec3d(1, 0, 0)) - Vec3d(0, 1, 0)) < 1e-9, "integrate");
    M3<double> R = FrameFromTwoAxes<double>(Vec3d(0, 0, -1), 2, Vec3d(1, 0, 0), 0);
    CHECK(std::fabs(Det(R) - 1) < 1e-12, "frame right-handed det=%f", Det(R));
    M3<double> R2 = FrameFromTwoAxes<double>(Vec3d(1, 0, 0), 0, Vec3d(0, 0, -1), 2);
    CHECK(std::fabs(Det(R2) - 1) < 1e-12, "frame2 det=%f", Det(R2));
}
static void TestCrypto() {
    std::puts("sha256 / hmac");
    uint8_t out[32];
    Sha256::Hash(reinterpret_cast<const uint8_t*>("abc"), 3, out);
    CHECK(Hex(out, 32) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", "sha abc");
    Sha256::Hash(nullptr, 0, out);
    CHECK(Hex(out, 32) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855", "sha empty");
    const char* two = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    Sha256::Hash(reinterpret_cast<const uint8_t*>(two), 56, out);
    CHECK(Hex(out, 32) == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1", "sha 2-block");
    // RFC 4231 test case 2
    HmacSha256(reinterpret_cast<const uint8_t*>("Jefe"), 4, reinterpret_cast<const uint8_t*>("what do ya want for nothing?"), 28, out);
    CHECK(Hex(out, 32) == "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843", "hmac rfc4231 #2");
    uint8_t k[20]; std::memset(k, 0x0b, 20);
    HmacSha256(k, 20, reinterpret_cast<const uint8_t*>("Hi There"), 8, out);
    CHECK(Hex(out, 32) == "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7", "hmac rfc4231 #1");
    CHECK(Crc16(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0x29B1, "crc16 check value");
}
struct Collect { int n = 0; uint8_t type = 0; std::vector<uint8_t> p; };
static void OnF(void* u, uint8_t t, const uint8_t* p, size_t n) { auto* c = static_cast<Collect*>(u); ++c->n; c->type = t; c->p.assign(p, p + n); }
static void TestFraming() {
    std::puts("framing / protocol");
    // COBS round trip including zeros and a 0xFF-long run
    for (int len : {0, 1, 2, 253, 254, 255, 300}) {
        std::vector<uint8_t> in(len), enc(len + len / 254 + 4), dec(len + 4);
        for (int i = 0; i < len; ++i) in[i] = (i % 7 == 0) ? 0 : static_cast<uint8_t>(i * 13 + 1);
        size_t e = CobsEncode(in.data(), in.size(), enc.data());
        bool no_zero = true; for (size_t i = 0; i < e; ++i) if (enc[i] == 0) no_zero = false;
        size_t d = CobsDecode(enc.data(), e, dec.data());
        CHECK(no_zero && d == in.size() && std::memcmp(dec.data(), in.data(), d) == 0, "cobs len %d", len);
    }
    SensorMsg s; s.seq = 42; s.t_ms = 1000; s.jd = 2461393.0; s.gyro = {0.1f, -0.2f, 0.3f}; s.st = {1, 0, 0, 0}; s.flags = 0x1F;
    uint8_t buf[kMaxFrame];
    size_t n = EncodeMsg(s, buf, sizeof buf);
    Collect c; FrameParser fp(&OnF, &c);
    fp.Feed(buf, n);
    SensorMsg r; Reader rd(c.p.data(), c.p.size());
    CHECK(c.n == 1 && c.type == kMsgSensor && r.Unpack(rd) && r.seq == 42 && r.jd == s.jd && r.gyro.y == -0.2f, "sensor roundtrip");
    // single bit flip must be rejected by the CRC
    int caught = 0, total = 0;
    for (size_t i = 0; i + 1 < n; ++i) for (int b = 0; b < 8; ++b) {
        uint8_t m[kMaxFrame]; std::memcpy(m, buf, n); m[i] ^= (1u << b);
        if (m[i] == 0) continue;
        Collect cc; FrameParser f2(&OnF, &cc); f2.Feed(m, n);
        ++total; if (cc.n == 0) ++caught;
    }
    CHECK(caught == total, "crc caught %d/%d bit flips", caught, total);
    // resync after garbage
    Collect c3; FrameParser f3(&OnF, &c3);
    uint8_t junk[] = {1, 2, 3, 0, 0, 9, 9};
    f3.Feed(junk, sizeof junk); f3.Feed(buf, n);
    CHECK(c3.n == 1, "resync after garbage");
    // telemetry, event round trips
    TelemetryMsg t; t.seq = 7; t.att_err_deg = 1.5f; t.q_est = {0.5f, 0.5f, 0.5f, 0.5f}; t.cmd_ok = 9;
    n = EncodeMsg(t, buf, sizeof buf);
    Collect c4; FrameParser f4(&OnF, &c4); f4.Feed(buf, n);
    TelemetryMsg t2; Reader r4(c4.p.data(), c4.p.size());
    CHECK(c4.n == 1 && t2.Unpack(r4) && t2.att_err_deg == 1.5f && t2.cmd_ok == 9, "telemetry roundtrip (%zu bytes)", c4.p.size());
    std::printf("  payload sizes: sensor %zu, telemetry %zu bytes\n", sizeof(buf) ? c.p.size() : 0, c4.p.size());
    // command authentication
    uint8_t key[32]; for (int i = 0; i < 32; ++i) key[i] = static_cast<uint8_t>(i);
    CommandMsg cm; cm.counter = 5; cm.id = kCmdSetMode; cm.len = 1; cm.payload[0] = 4; cm.Sign(key, 32);
    CHECK(cm.Verify(key, 32), "valid tag");
    CommandMsg bad = cm; bad.payload[0] = 5;
    CHECK(!bad.Verify(key, 32), "tampered payload rejected");
    bad = cm; bad.counter = 6;
    CHECK(!bad.Verify(key, 32), "tampered counter rejected");
    uint8_t key2[32]; std::memcpy(key2, key, 32); key2[31] ^= 1;
    CHECK(!cm.Verify(key2, 32), "wrong key rejected");
}
static void TestOrbit() {
    std::puts("orbit mechanics");
    sim::Elements el; el.a = 6.928e6; el.e = 0.02; el.i = 97.6 * kDeg2Rad; el.raan = 1.0; el.argp = 0.5; el.nu = 0.7;
    sim::OrbitState s = sim::ElementsToState(el);
    sim::Elements b = sim::StateToElements(s.r, s.v);
    CHECK(std::fabs(b.a - el.a) < 1e-3 && std::fabs(b.e - el.e) < 1e-9 && std::fabs(sim::WrapPi(b.nu - el.nu)) < 1e-9 && std::fabs(sim::WrapPi(b.raan - el.raan)) < 1e-9, "elements roundtrip");
    // energy and angular momentum conserved by analytic propagation
    sim::OrbitState p = sim::KeplerPropagate(s, 3000, false);
    double E0 = Dot(s.v, s.v) / 2 - kMuEarth / Norm(s.r), E1 = Dot(p.v, p.v) / 2 - kMuEarth / Norm(p.r);
    CHECK(std::fabs(E1 - E0) / std::fabs(E0) < 1e-10, "energy conserved");
    // full orbit returns to start
    double T = sim::Period(el.a);
    sim::OrbitState full = sim::KeplerPropagate(s, T, false);
    CHECK(Norm(full.r - s.r) < 1e-2, "period closes: %.3g m", Norm(full.r - s.r));
    // RK4 two-body must agree with Kepler to centimetres over an orbit
    sim::World w; w.j2 = false; w.drag = false; w.ic.orbit = el; w.ic.w0 = Vec3d(); w.sc.residual_dipole = Vec3d(); w.Reset(1);
    sim::ActuatorCmd none;
    for (int i = 0; i < static_cast<int>(T / 0.02); ++i) w.Step(none, 0.02);
    sim::OrbitState k = sim::KeplerPropagate(sim::ElementsToState(el), w.truth.t, false);
    CHECK(Norm(k.r - w.truth.r) < 0.5, "RK4 vs Kepler after one orbit: %.4f m", Norm(k.r - w.truth.r));
    // J2: numerical RAAN drift for a sun-synchronous inclination ~ +0.9856 deg/day
    sim::Elements sso; sso.a = kRadiusEarth + 550e3; sso.e = 0.0005; sso.i = 97.6 * kDeg2Rad;
    sim::Elements d = sim::PropagateElements(sso, 86400.0);
    double drift = sim::WrapPi(d.raan - sso.raan) * kRad2Deg;
    CHECK(std::fabs(drift - 0.9856) < 0.12, "SSO nodal drift %.4f deg/day", drift);
    // eclipse geometry
    CHECK(InEclipse(Vec3d(-7e6, 0, 0), Vec3d(1, 0, 0)) && !InEclipse(Vec3d(7e6, 0, 0), Vec3d(1, 0, 0)) && !InEclipse(Vec3d(0, 7e6, 0), Vec3d(1, 0, 0)), "eclipse");
    // sun direction at the March equinox ~ +X, at the June solstice declination ~ +23.4 deg
    Vec3d sun = SunDirectionEci(JulianDate(2026, 3, 20, 14, 46));
    CHECK(sun.x > 0.999 && std::fabs(sun.z) < 0.01, "equinox sun %.4f %.4f", sun.x, sun.z);
    Vec3d sj = SunDirectionEci(JulianDate(2026, 6, 21, 8, 24));
    CHECK(std::fabs(std::asin(sj.z) * kRad2Deg - 23.44) < 0.1, "solstice dec %.3f", std::asin(sj.z) * kRad2Deg);
    // geodetic round trip
    Geodetic g = EcefToGeodetic(GeodeticToEcef(0.7, -1.2, 450.0));
    CHECK(std::fabs(g.lat - 0.7) < 1e-9 && std::fabs(g.lon + 1.2) < 1e-12 && std::fabs(g.alt - 450) < 1e-3, "geodetic");
    // Julian date: 2000-01-01 12:00 = 2451545.0
    CHECK(std::fabs(JulianDate(2000, 1, 1, 12) - 2451545.0) < 1e-9, "JD J2000");
}
static void TestDynamics() {
    std::puts("rigid-body dynamics");
    // torque-free: angular momentum (inertial) and kinetic energy are conserved
    sim::World w; w.j2 = false; w.drag = false; w.sc.residual_dipole = Vec3d(); w.ic.w0 = Vec3d(0.1, 0.4, -0.2); w.Reset(3);
    sim::ActuatorCmd none;
    // remove gravity-gradient by using a huge orbit radius
    w.ic.orbit.a = 4.2e9; w.Reset(3);
    Vec3d H0 = Rotate(w.truth.q, w.BodyMomentum());
    double T0 = 0.5 * Dot(w.truth.w, w.sc.J * w.truth.w);
    for (int i = 0; i < 5000; ++i) w.Step(none, 0.02);
    Vec3d H1 = Rotate(w.truth.q, w.BodyMomentum());
    double T1 = 0.5 * Dot(w.truth.w, w.sc.J * w.truth.w);
    CHECK(Norm(H1 - H0) / Norm(H0) < 1e-3, "H drift %.2e", Norm(H1 - H0) / Norm(H0));
    CHECK(std::fabs(T1 - T0) / T0 < 1e-3, "T drift %.2e", std::fabs(T1 - T0) / T0);
    // wheel torque exchanges momentum with the body but conserves the total
    sim::World w2; w2.j2 = false; w2.drag = false; w2.sc.residual_dipole = Vec3d(); w2.ic.w0 = Vec3d(); w2.ic.orbit.a = 4.2e9; w2.sc.wheel.visc = 0; w2.sc.wheel.coulomb = 0; w2.Reset(1);
    sim::ActuatorCmd c; c.wheel_tq = Vec3d(2e-3, 0, 0);
    for (int i = 0; i < 500; ++i) w2.Step(c, 0.02);
    Vec3d Ht = w2.BodyMomentum();
    CHECK(Norm(Ht) < 1e-6 && w2.truth.w.x < -0.01 && w2.truth.wheel_w.x > 1, "momentum exchange w=%.4f om=%.2f |H|=%.2e", w2.truth.w.x, w2.truth.wheel_w.x, Norm(Ht));
}
int main() {
    TestMath(); TestCrypto(); TestFraming(); TestOrbit(); TestDynamics();
    std::printf("\n%d checks, %d failed\n", g_n, g_fail);
    return g_fail ? 1 : 0;
}
