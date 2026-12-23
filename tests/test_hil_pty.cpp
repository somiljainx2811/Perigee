// Hardware-in-the-loop path test without hardware: a pseudo-terminal pair stands in for the USB cable.
// One end runs a "fake ESP32" thread (the real sc::FlightNode fed with whatever bytes arrive); the other
// end is opened by the real SerialPort / SerialTransport / Mission HIL code. POSIX only.
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

#include "ground/mission.h"

using namespace sc;
static std::atomic<bool> g_stop{false};
static int g_master = -1;
static void Tx(void*, const uint8_t* d, size_t n) { size_t off = 0; while (off < n) { ssize_t w = ::write(g_master, d + off, n - off); if (w < 0) { usleep(100); continue; } off += static_cast<size_t>(w); } }
static uint32_t Ms() { using namespace std::chrono; return static_cast<uint32_t>(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count()); }
static uint32_t Us() { using namespace std::chrono; return static_cast<uint32_t>(duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count()); }

int main() {
    g_master = posix_openpt(O_RDWR | O_NOCTTY);
    if (g_master < 0 || grantpt(g_master) || unlockpt(g_master)) { std::puts("pty unavailable: SKIP"); return 0; }
    std::string slave = ptsname(g_master);
    std::printf("pty slave: %s\n", slave.c_str());

    FlightNode* node = new FlightNode(&Tx, nullptr);
    node->Begin(FswParams(), Ms(), &Us);
    std::thread esp([&] {   // the "ESP32": reads bytes, runs the node, writes replies; chops reads to mimic UART chunking
        uint8_t buf[37];
        while (!g_stop) {
            pollfd p{g_master, POLLIN, 0};
            if (poll(&p, 1, 2) > 0 && (p.revents & POLLIN)) {
                ssize_t n = ::read(g_master, buf, sizeof buf);
                if (n > 0) node->OnBytes(buf, static_cast<size_t>(n), Ms());
            }
            node->Poll(Ms());
        }
    });

    int fail = 0;
    {
        Mission m;
        m.running = true;
        if (!m.ConnectHil(slave, 921600)) { std::printf("FAIL: cannot open %s (%s)\n", slave.c_str(), m.link_error.c_str()); g_stop = true; esp.join(); return 1; }
        // line noise before the first frame (what the ESP32 boot ROM would print): must be ignored
        const char* noise = "ets Jun  8 2016 00:22:57\r\nrst:0x1 (POWERON_RESET)\r\n";
        if (::write(g_master, noise, strlen(noise)) < 0) std::puts("noise write failed");
        auto t0 = std::chrono::steady_clock::now();
        m.RunFor(400);
        double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const auto& tm = m.gs.tm;
        double est = (tm.flags & kTfEkfInit) ? AngleBetween(tm.q_est.as<double>(), m.world.truth.q) * kRad2Deg : 999;
        std::printf("HIL(pty): 400 s simulated in %.1f s wall, mode=%s, est error %.4f deg, rtt %.2f ms, frames tx/rx %llu/%llu, crc errors %u, stalls %llu\n",
                    wall, ground::ModeName(tm.mode), est, m.link.stats.rtt_ms, (unsigned long long)m.link.stats.tx_frames, (unsigned long long)m.link.stats.rx_frames,
                    m.link.stats.crc_errors, (unsigned long long)m.hil_stalls);
        auto check = [&](bool c, const char* what) { std::printf("  %s %s\n", c ? "ok  " : "FAIL", what); if (!c) ++fail; };
        check(m.gs.have_tm, "telemetry received over the serial link");
        check(tm.mode == kModeNadir, "spacecraft reached NADIR under HIL");
        check(est < 0.5, "attitude estimate converged");
        check(m.link.stats.rx_frames > 15000, "actuator + telemetry frames flowed");
        // authenticated command over the same link
        m.CmdSetMode(kModeSun); m.RunFor(2);
        check(m.gs.tm.mode == kModeSun, "authenticated SET_MODE command accepted over serial");
        m.SendForged(); m.RunFor(2);
        bool rejected = false; for (auto& c : m.gs.cmds) if (c.forged && c.result == kResBadAuth) rejected = true;
        check(rejected, "forged command rejected over serial");
    }
    g_stop = true; esp.join();
    delete node;
    std::printf("%s\n", fail ? "HIL pty test FAILED" : "HIL pty test passed");
    return fail ? 1 : 0;
}
