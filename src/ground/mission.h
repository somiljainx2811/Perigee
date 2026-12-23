// mission.h - one complete mission: simulated world + data link + flight computer + ground station.
// Single-threaded: the UI (or a validation test) calls Advance(), which steps the physics at a
// fixed 50 Hz of simulated time and exchanges SENSOR/ACTUATOR frames with the flight computer.
#pragma once
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "core/fsw.h"
#include "ground/ground_station.h"
#include "link/link.h"
#include "sim/world.h"

namespace sc {

class Mission {
public:
    sim::World world;
    link::Link link;
    ground::GroundStation gs;
    FswParams fsw;
    struct GainEdit { double kp = 0.35, ki = 0.002, kd = 1.0, qa = 600, qr = 20, r = 1.1e5, slew_w = 1.5, slew_a = 0.5; } gains;   // values being edited in the UI
    uint64_t seed = 1;
    double speed = 1.0;
    bool running = false;
    bool hil = false;
    std::string link_error;
    bool fault_on[sim::kFkCount] = {false};
    double fault_mag[sim::kFkCount];
    uint32_t actuator_age_steps = 0;
    bool watchdog_tripped = false;
    uint64_t hil_stalls = 0;
    ActuatorMsg last_act;
    CommandMsg last_cmd;
    bool have_last_cmd = false;

    Mission() {
        for (int i = 0; i < sim::kFkCount; ++i) fault_mag[i] = sim::FaultCatalog(i).default_mag;
        Reset();
    }

    double time() const { return world.truth.t; }

    void Reset() {
        link.Attach(nullptr);
        world.Reset(seed);
        link.Seed(seed + 99);
        gs.Reset();
        seq_ = 0; last_act = ActuatorMsg(); have_act_ = false; last_act_t_ = 0; last_act_seq_ = 0;
        for (auto& f : fault_on) f = false;
        acc_ = 0; hil_stalls = 0; watchdog_tripped = false; hil = false; link_error.clear();
        ConnectSil();
    }
    void ConnectSil() {
        link.Attach(std::make_unique<link::LoopbackTransport>(fsw));
        hil = false;
        have_act_ = false;
    }
    bool ConnectHil(const std::string& port, int baud) {
        auto t = std::make_unique<link::SerialTransport>();
        std::string err;
        if (!t->Open(port, baud, &err)) { link_error = err; return false; }
        link.Attach(std::move(t));
        hil = true; link_error.clear(); have_act_ = false; link_lost_logged_ = false;
        gs.AddLog(time(), 0, "Hardware-in-the-loop: connected to " + port);
        return true;
    }
    link::LoopbackTransport* sil() { return link.loopback(); }
    FlightSoftware* sil_fsw() { auto* l = link.loopback(); return l ? &l->node().fsw : nullptr; }

    // Called every UI frame. Steps as much simulated time as wall time (x speed) allows.
    void Advance(double wall_dt, double budget_ms = 8.0) {
        if (!running) return;
        acc_ += std::min(wall_dt, 0.1) * speed;
        auto t0 = std::chrono::steady_clock::now();
        while (acc_ >= world.dt) {
            if (!StepOnce()) break;
            acc_ -= world.dt;
            double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            if (ms > budget_ms) { acc_ = std::min(acc_, 0.1); break; }
        }
    }
    // Runs a fixed span of simulated time as fast as possible (tests, validation). In HIL it waits for the flight computer.
    void RunFor(double sim_seconds) {
        const double end = world.truth.t + sim_seconds - 1e-9;
        auto wall0 = std::chrono::steady_clock::now();
        while (world.truth.t < end) {
            if (!StepOnce() && std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count() > 120.0 + sim_seconds) break;
        }
    }

    bool StepOnce() {
        double now = world.truth.t;
        if (hil && !link.Connected() && !link_lost_logged_) {   // cable pulled / device reset: say so once, keep the physics honest
            link_lost_logged_ = true;
            link_error = "serial link lost - the actuator watchdog is holding wheel speeds";
            gs.AddLog(now, 2, "[LINK] serial connection to the flight computer was lost");
        }
        link.Pump(now);
        Consume(now);
        if (hil && link.Connected()) {   // flow control: never run far ahead of the flight computer
            auto w0 = std::chrono::steady_clock::now();
            while (static_cast<int>(seq_) - 1 - static_cast<int>(last_act_seq_) > 3 && have_act_) {
                link.Pump(now); Consume(now);
                if (std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count() > 2.0) break;
            }
            if (static_cast<int>(seq_) - 1 - static_cast<int>(last_act_seq_) > 3 && have_act_) {
                if (++stall_frames_ < 15) { ++hil_stalls; return false; }
            }
            stall_frames_ = 0;
        }
        RunPlan(now);
        // actuators: ZOH of the newest reply, with a hardware watchdog that zeros them if the flight computer goes silent
        sim::ActuatorCmd cmd;
        watchdog_tripped = have_act_ && (now - last_act_t_ > 0.2);
        if (have_act_ && !watchdog_tripped) { cmd.wheel_tq = last_act.wheel_tq.as<double>(); cmd.mtq = last_act.mtq.as<double>(); hold_valid_ = false; }
        else if (watchdog_tripped) {
            // wheel drive electronics fall back to a local speed-hold loop; magnetorquers switch off
            if (!hold_valid_) { hold_w_ = world.truth.wheel_w; hold_valid_ = true; }
            for (int i = 0; i < 3; ++i) cmd.wheel_tq[i] = Clamp(-6e-5 * (world.truth.wheel_w[i] - hold_w_[i]), -2e-3, 2e-3) + (std::fabs(world.truth.wheel_w[i]) > 1 ? Sign(world.truth.wheel_w[i]) * (2e-5 + 2e-7 * std::fabs(world.truth.wheel_w[i])) : 0.0);
        }
        SensorMsg s = world.Sense(seq_++);
        link.NoteSensorSent(s.seq, now);
        link.Send(s, now);
        link.Pump(now);
        Consume(now);   // SIL replies arrive here and are applied on the next step (one-sample latency)
        world.Step(cmd, world.dt);
        if (world.step_count % 5 == 0) {
            const TelemetryMsg* est = gs.have_tm ? &gs.tm : nullptr;
            gs.OnTruthOnly(world.truth.t, world, est);
        }
        return true;
    }

    // ------------------------------------------------------------ commanding
    void SendCmd(const CommandMsg& c, const std::string& desc, bool forged = false) {
        gs.cmds.push_back({c.counter, c.id, time(), -1, desc, forged});
        if (gs.cmds.size() > 500) gs.cmds.erase(gs.cmds.begin(), gs.cmds.begin() + 100);
        if (!forged) { last_cmd = c; have_last_cmd = true; }
        gs.AddLog(time(), 0, std::string(forged ? "> (attack) " : "> ") + desc + "   [#" + std::to_string(c.counter) + "]", false, 1);
        link.Send(c, time());
    }
    template <class F> void Cmd(uint8_t id, const std::string& desc, F fill) {
        uint8_t buf[kCmdPayloadMax];
        Writer w(buf, sizeof(buf));
        fill(w);
        SendCmd(gs.Build(id, &w), desc);
    }
    void CmdSetMode(int m) { Cmd(kCmdSetMode, std::string("mode ") + ground::ModeName(m), [&](Writer& w) { w.U8(static_cast<uint8_t>(m)); }); }
    void CmdPointEuler(double roll, double pitch, double yaw) {
        Quatf q = FromEulerZYX<double>(roll * kDeg2Rad, pitch * kDeg2Rad, yaw * kDeg2Rad).as<float>();
        char b[96]; std::snprintf(b, sizeof b, "point inertial r%.0f p%.0f y%.0f", roll, pitch, yaw);
        Cmd(kCmdPointInertial, b, [&](Writer& w) { w.Quat(q); });
    }
    void CmdTarget(double lat, double lon, double alt) {
        char b[96]; std::snprintf(b, sizeof b, "target %.2f, %.2f", lat, lon);
        Cmd(kCmdSetTarget, b, [&](Writer& w) { w.F32(static_cast<float>(lat)); w.F32(static_cast<float>(lon)); w.F32(static_cast<float>(alt)); });
    }
    void CmdController(int t) { Cmd(kCmdSetController, t ? "controller LQR" : "controller PID", [&](Writer& w) { w.U8(static_cast<uint8_t>(t)); }); }
    void CmdPid(double kp, double ki, double kd) { Cmd(kCmdSetPidGains, "pid gains", [&](Writer& w) { w.F32(static_cast<float>(kp)); w.F32(static_cast<float>(ki)); w.F32(static_cast<float>(kd)); }); }
    void CmdLqr(double qa, double qr, double r) { Cmd(kCmdSetLqr, "lqr weights", [&](Writer& w) { w.F32(static_cast<float>(qa)); w.F32(static_cast<float>(qr)); w.F32(static_cast<float>(r)); }); }
    void CmdSlew(double wmax_dps, double amax) { Cmd(kCmdSetSlewLimits, "slew limits", [&](Writer& w) { w.F32(static_cast<float>(wmax_dps)); w.F32(static_cast<float>(amax)); }); }
    void CmdClearFaults(uint32_t mask = 0xFFFFFFFFu) { Cmd(kCmdClearFaults, "clear faults", [&](Writer& w) { w.U32(mask); }); }
    void CmdAutoRecover(bool on) { Cmd(kCmdSetAutoRecover, on ? "auto-recover on" : "auto-recover off", [&](Writer& w) { w.U8(on); }); }
    void CmdResetFilter() { Cmd(kCmdResetFilter, "reset filter", [](Writer&) {}); }
    void CmdSensorMask(uint8_t m) { Cmd(kCmdSetSensorMask, "sensor mask", [&](Writer& w) { w.U8(m); }); }
    void CmdMomDump(int v) { Cmd(kCmdMomentumDump, v == 1 ? "momentum dump force" : v == 2 ? "momentum dump inhibit" : "momentum dump auto", [&](Writer& w) { w.U8(static_cast<uint8_t>(v)); }); }
    void CmdNoop() { Cmd(kCmdNoop, "noop", [](Writer&) {}); }

    // Security test vectors.
    void SendForged() {      // right format, wrong key
        CommandMsg c; c.counter = gs.counter + 1000; c.id = kCmdSetMode; c.len = 1; c.payload[0] = kModeSafe;
        uint8_t bad[32]; for (int i = 0; i < 32; ++i) bad[i] = static_cast<uint8_t>(i * 7 + 3);
        c.Sign(bad, sizeof bad);
        SendCmd(c, "FORGED set-mode SAFE (wrong key)", true);
    }
    void SendReplay() {
        if (!have_last_cmd) return;
        SendCmd(last_cmd, std::string("REPLAY of ") + ground::CmdName(last_cmd.id), true);
    }
    void SendTampered() {
        if (!have_last_cmd) return;
        CommandMsg c = last_cmd;
        c.counter = gs.counter + 1;
        c.Sign(gs.key, 32);
        if (c.len) c.payload[0] ^= 0x01; else { c.len = 1; c.payload[0] = 1; }   // altered after signing
        SendCmd(c, "TAMPERED payload (tag no longer valid)", true);
    }

    // ------------------------------------------------------------ fault injection
    void InjectFault(int kind, bool on) {
        sim::SetFault(world.faults, kind, on, fault_mag[kind]);
        fault_on[kind] = on;
        gs.AddLog(time(), on ? 1 : 0, std::string(on ? "[SIM] fault injected: " : "[SIM] fault removed: ") + sim::FaultCatalog(kind).name);
    }
    void Impulse(double micro_nms) {
        world.ApplyImpulse(Vec3d(0.6, -0.5, 0.62) * (micro_nms * 1e-3));
        gs.AddLog(time(), 1, "[SIM] angular impulse hit");
    }
    void Blackout(double seconds) {
        link.imp.blackout = true; link.imp.blackout_until = time() + seconds;
        gs.AddLog(time(), 1, "[SIM] link blackout");
    }

    // ------------------------------------------------------------ plan
    void RunPlan(double now) {
        for (auto& p : gs.plan) {
            if (p.done || p.t > now) continue;
            p.done = true;
            switch (p.kind) {
                case ground::PK_MODE: CmdSetMode(static_cast<int>(p.a)); break;
                case ground::PK_POINT_EULER: CmdPointEuler(p.a, p.b, p.c); break;
                case ground::PK_TARGET_TRACK: CmdTarget(p.a, p.b, 0); CmdSetMode(kModeTrack); break;
                case ground::PK_CONTROLLER: CmdController(static_cast<int>(p.a)); break;
                case ground::PK_FAULT_ON: fault_mag[static_cast<int>(p.a)] = p.b > 0 ? p.b : fault_mag[static_cast<int>(p.a)]; InjectFault(static_cast<int>(p.a), true); break;
                case ground::PK_FAULT_OFF: InjectFault(static_cast<int>(p.a), false); break;
                case ground::PK_IMPULSE: Impulse(p.a); break;
                case ground::PK_BLACKOUT: Blackout(p.a); break;
                case ground::PK_CLEAR_FAULTS: CmdClearFaults(); break;
            }
        }
    }

private:
    void Consume(double now) {
        for (const auto& a : link.actuators) { last_act = a; have_act_ = true; last_act_t_ = now; last_act_seq_ = a.seq; }
        link.actuators.clear();
        for (const auto& m : link.telemetry) gs.OnTelemetry(m, now, &world.truth);
        link.telemetry.clear();
        for (const auto& a : link.acks) {
            for (auto it = gs.cmds.rbegin(); it != gs.cmds.rend(); ++it)
                if (it->counter == a.counter && it->result < 0) { it->result = a.result; break; }
            gs.AddLog(now, a.result == kResOk ? 0 : 1, std::string("  ack #") + std::to_string(a.counter) + ": " + ground::ResultName(a.result), false, 1);
            if (a.result == kResBadAuth || a.result == kResReplay)
                gs.AddLog(now, 1, std::string("Uplink rejected: ") + ground::ResultName(a.result), true);
        }
        link.acks.clear();
        for (const auto& e : link.events) gs.AddLog(now, e.severity, ground::EventText(e), e.code == kEvAuthReject || e.code == kEvReplayReject);
        link.events.clear();
    }
    uint32_t seq_ = 0, last_act_seq_ = 0;
    bool have_act_ = false;
    double last_act_t_ = 0, acc_ = 0;
    int stall_frames_ = 0;
    bool link_lost_logged_ = false;
    bool hold_valid_ = false;
    Vec3d hold_w_;
};

}  // namespace sc
