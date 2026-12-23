// flight_node.h - the byte-stream face of the flight computer. It owns the frame parser and
// the FlightSoftware instance, turns incoming SENSOR frames into ACTUATOR replies, schedules
// telemetry, and answers commands. It knows nothing about serial ports or RTOS tasks: the
// ESP32 firmware feeds it UART bytes from a FreeRTOS task, the desktop SIL harness feeds it
// the bytes of an in-process loopback link. Identical code, identical behaviour.
#pragma once
#include "core/fsw.h"
#include "core/protocol.h"

namespace sc {

class FlightNode {
public:
    using TxFn = void (*)(void* user, const uint8_t* data, size_t n);

    FlightSoftware fsw;
    uint32_t heap_free = 0;
    uint32_t telemetry_period_ms = 100;   // in spacecraft/simulation time

    FlightNode(TxFn tx, void* user) : tx_(tx), user_(user), parser_(&FlightNode::OnFrameThunk, this) {}

    void Begin(const FswParams& p, uint32_t now_ms, uint32_t (*micros_fn)() = nullptr) {
        fsw.micros_fn = micros_fn;
        fsw.Init(p, now_ms);
        Flush();
    }

    void OnBytes(const uint8_t* d, size_t n, uint32_t now_ms) {
        now_ = now_ms;
        uint32_t crc_before = parser_.stats().crc_errors + parser_.stats().malformed;
        parser_.Feed(d, n);
        uint32_t crc_after = parser_.stats().crc_errors + parser_.stats().malformed;
        for (uint32_t i = crc_before; i < crc_after; ++i) fsw.NoteRxCrcError(now_ms);
    }

    // Call regularly (e.g. every 10 ms) with a monotonic clock: detects loss of the sensor stream.
    void Poll(uint32_t now_ms) {
        now_ = now_ms;
        if (fsw.sens_rx > 0 && now_ms - fsw.last_sensor_now() > 250) {
            fsw.OnSensorTimeout(now_ms);
            if (now_ms - last_idle_tm_ >= 500) {
                last_idle_tm_ = now_ms;
                Send(fsw.MakeTelemetry(now_ms, heap_free, static_cast<uint16_t>(parser_.stats().crc_errors)));
            }
            Flush();
        }
    }

    const ParserStats& rx_stats() const { return parser_.stats(); }
    uint32_t frames_sent() const { return frames_sent_; }

private:
    static void OnFrameThunk(void* self, uint8_t type, const uint8_t* payload, size_t len) {
        static_cast<FlightNode*>(self)->OnFrame(type, payload, len);
    }
    void OnFrame(uint8_t type, const uint8_t* payload, size_t len) {
        Reader r(payload, len);
        if (type == kMsgSensor) {
            SensorMsg s;
            if (!s.Unpack(r)) return;
            ActuatorMsg a = fsw.Step(s, now_);
            Send(a);
            if (!tm_started_ || s.t_ms - last_tm_ms_ >= telemetry_period_ms) {
                tm_started_ = true;
                last_tm_ms_ = s.t_ms;
                Send(fsw.MakeTelemetry(now_, heap_free, static_cast<uint16_t>(parser_.stats().crc_errors)));
            }
            Flush();
        } else if (type == kMsgCommand) {
            CommandMsg c;
            if (!c.Unpack(r)) { AckMsg a; a.result = kResMalformed; Send(a); return; }
            CmdResult res = fsw.ProcessCommand(c, now_);
            AckMsg a;
            a.counter = c.counter; a.id = c.id; a.result = res;
            Send(a);
            Flush();
        }
    }
    template <class Msg> void Send(const Msg& m) {
        uint8_t buf[kMaxFrame];
        size_t n = EncodeMsg(m, buf, sizeof(buf));
        if (n && tx_) { tx_(user_, buf, n); ++frames_sent_; }
    }
    void Flush() {
        EventMsg e;
        while (fsw.PopEvent(&e)) Send(e);
    }

    TxFn tx_;
    void* user_;
    FrameParser parser_;
    uint32_t now_ = 0, last_tm_ms_ = 0, last_idle_tm_ = 0, frames_sent_ = 0;
    bool tm_started_ = false;
};

}  // namespace sc
