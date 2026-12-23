// link.h - the laptop's end of the spacecraft data link.
//
//   Transport : raw bytes to/from "something that is the flight computer"
//               - LoopbackTransport : in-process FlightNode (software-in-the-loop)
//               - SerialTransport   : a real ESP32 on a USB serial port (hardware-in-the-loop)
//   Link      : framing, CRC/COBS, fault-injecting impairments (drops, bit errors, latency,
//               blackout), statistics, and decoding into typed message queues.
//
// Impairments are applied per frame in both directions and work identically for SIL and HIL,
// so communication-failure scenarios can be exercised against the real hardware too.
#pragma once
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "core/flight_node.h"
#include "core/protocol.h"
#include "link/serial.h"
#include "sim/world.h"

namespace sc::link {

class Transport {
public:
    virtual ~Transport() = default;
    virtual void Write(const uint8_t* d, size_t n, double now_s) = 0;
    virtual size_t Read(uint8_t* buf, size_t cap) = 0;
    virtual bool Connected() const = 0;
    virtual std::string Name() const = 0;
    virtual bool IsHardware() const { return false; }
};

class LoopbackTransport : public Transport {
public:
    explicit LoopbackTransport(const FswParams& p) : node_(&LoopbackTransport::TxThunk, this) {
        node_.Begin(p, 0, &Micros);
    }
    void Write(const uint8_t* d, size_t n, double now_s) override {
        node_.OnBytes(d, n, static_cast<uint32_t>(now_s * 1000.0 + 0.5));
    }
    void Tick(double now_s) { node_.Poll(static_cast<uint32_t>(now_s * 1000.0 + 0.5)); }
    size_t Read(uint8_t* buf, size_t cap) override {
        size_t n = rx_.size() < cap ? rx_.size() : cap;
        for (size_t i = 0; i < n; ++i) { buf[i] = rx_.front(); rx_.pop_front(); }
        return n;
    }
    bool Connected() const override { return true; }
    std::string Name() const override { return "In-process flight computer (SIL)"; }
    FlightNode& node() { return node_; }

private:
    static void TxThunk(void* self, const uint8_t* d, size_t n) {
        auto* s = static_cast<LoopbackTransport*>(self);
        for (size_t i = 0; i < n; ++i) s->rx_.push_back(d[i]);
    }
    static uint32_t Micros();
    FlightNode node_;
    std::deque<uint8_t> rx_;
};

class SerialTransport : public Transport {
public:
    bool Open(const std::string& path, int baud, std::string* err) { name_ = path; return port_.Open(path, baud, err); }
    void Close() { port_.Close(); }
    void Write(const uint8_t* d, size_t n, double) override { if (port_.IsOpen()) port_.Write(d, static_cast<int>(n)); }
    size_t Read(uint8_t* buf, size_t cap) override {
        int n = port_.Read(buf, static_cast<int>(cap));
        if (n < 0) { error_ = true; return 0; }
        return static_cast<size_t>(n);
    }
    bool Connected() const override { return port_.IsOpen() && !error_; }
    std::string Name() const override { return "ESP32 on " + name_; }
    bool IsHardware() const override { return true; }

private:
    SerialPort port_;
    std::string name_;
    bool error_ = false;
};

struct Impairment {
    double drop_prob = 0;       // per frame, each direction
    double corrupt_prob = 0;    // per frame: flips 1-3 random bits (the CRC must catch it)
    double latency_s = 0;       // added one-way delay
    bool blackout = false;      // total loss of link
    double blackout_until = -1; // scheduled blackout end (sim time); <0 = none
};

struct LinkStats {
    uint64_t tx_frames = 0, rx_frames = 0, tx_bytes = 0, rx_bytes = 0;
    uint64_t dropped = 0, corrupted = 0;
    uint32_t crc_errors = 0;
    double rtt_ms = 0, rtt_max_ms = 0;
};

class Link {
public:
    Impairment imp;
    LinkStats stats;
    std::vector<sim::Rng> rng_unused_;

    std::vector<ActuatorMsg> actuators;
    std::vector<TelemetryMsg> telemetry;
    std::vector<AckMsg> acks;
    std::vector<EventMsg> events;

    Link() : parser_(&Link::OnFrame, this) {}
    void Attach(std::unique_ptr<Transport> t) { transport_ = std::move(t); parser_.ResetStats(); stats = LinkStats(); tx_q_.clear(); rx_q_.clear(); pending_.clear(); }
    Transport* transport() { return transport_.get(); }
    LoopbackTransport* loopback() { return dynamic_cast<LoopbackTransport*>(transport_.get()); }
    bool Connected() const { return transport_ && transport_->Connected(); }
    void Seed(uint64_t s) { rng_.Seed(s); }

    template <class Msg> void Send(const Msg& m, double now) {
        uint8_t buf[kMaxFrame];
        size_t n = EncodeMsg(m, buf, sizeof(buf));
        if (n) QueueUp(buf, n, now);
    }
    void SendRaw(const uint8_t* frame, size_t n, double now) { QueueUp(frame, n, now); }
    void NoteSensorSent(uint32_t seq, double now) { sent_times_.push_back({seq, now}); if (sent_times_.size() > 64) sent_times_.pop_front(); }

    // Moves due frames onto the wire and decodes whatever came back.
    void Pump(double now) {
        if (imp.blackout_until >= 0 && now >= imp.blackout_until) { imp.blackout = false; imp.blackout_until = -1; }
        if (!transport_) return;
        while (!tx_q_.empty() && tx_q_.front().due <= now) {
            transport_->Write(tx_q_.front().bytes.data(), tx_q_.front().bytes.size(), now);
            tx_q_.pop_front();
        }
        if (auto* lb = loopback()) lb->Tick(now);
        uint8_t buf[512];
        for (;;) {
            size_t n = transport_->Read(buf, sizeof(buf));
            if (!n) break;
            stats.rx_bytes += n;
            for (size_t i = 0; i < n; ++i) {
                pending_.push_back(buf[i]);
                if (buf[i] == 0) { Downlink(std::move(pending_), now); pending_.clear(); }
                else if (pending_.size() > 1024) pending_.clear();
            }
        }
        while (!rx_q_.empty() && rx_q_.front().due <= now) {
            now_ = now;
            parser_.Feed(rx_q_.front().bytes.data(), rx_q_.front().bytes.size());
            rx_q_.pop_front();
        }
        stats.crc_errors = parser_.stats().crc_errors + parser_.stats().malformed;
    }
    void ClearQueues() { actuators.clear(); telemetry.clear(); acks.clear(); events.clear(); }

private:
    struct Timed { double due; std::vector<uint8_t> bytes; };
    struct Sent { uint32_t seq; double t; };

    bool Lose(double) { return imp.blackout || (imp.drop_prob > 0 && rng_.Uniform() < imp.drop_prob); }
    void Corrupt(std::vector<uint8_t>& b) {
        if (imp.corrupt_prob > 0 && rng_.Uniform() < imp.corrupt_prob && b.size() > 2) {
            int flips = 1 + static_cast<int>(rng_.Uniform() * 3);
            for (int i = 0; i < flips; ++i) {
                size_t at = static_cast<size_t>(rng_.Uniform() * (b.size() - 1));
                uint8_t v = static_cast<uint8_t>(b[at] ^ (1u << (static_cast<int>(rng_.Uniform() * 8))));
                if (v != 0) b[at] = v;  // never fabricate a delimiter
            }
            ++stats.corrupted;
        }
    }
    void QueueUp(const uint8_t* d, size_t n, double now) {
        ++stats.tx_frames; stats.tx_bytes += n;
        if (Lose(now)) { ++stats.dropped; return; }
        std::vector<uint8_t> b(d, d + n);
        Corrupt(b);
        tx_q_.push_back({now + imp.latency_s, std::move(b)});
    }
    void Downlink(std::vector<uint8_t> frame, double now) {
        if (Lose(now)) { ++stats.dropped; return; }
        Corrupt(frame);
        rx_q_.push_back({now + imp.latency_s, std::move(frame)});
    }
    static void OnFrame(void* self, uint8_t type, const uint8_t* p, size_t n) { static_cast<Link*>(self)->Dispatch(type, p, n); }
    void Dispatch(uint8_t type, const uint8_t* p, size_t n) {
        Reader r(p, n);
        ++stats.rx_frames;
        switch (type) {
            case kMsgActuator: { ActuatorMsg m; if (m.Unpack(r)) {
                actuators.push_back(m);
                for (auto it = sent_times_.begin(); it != sent_times_.end(); ++it) if (it->seq == m.seq) {
                    double rtt = (now_ - it->t) * 1000.0;
                    stats.rtt_ms = stats.rtt_ms * 0.95 + rtt * 0.05;
                    if (rtt > stats.rtt_max_ms) stats.rtt_max_ms = rtt;
                    break; }
            } break; }
            case kMsgTelemetry: { TelemetryMsg m; if (m.Unpack(r)) telemetry.push_back(m); break; }
            case kMsgAck: { AckMsg m; if (m.Unpack(r)) acks.push_back(m); break; }
            case kMsgEvent: { EventMsg m; if (m.Unpack(r)) events.push_back(m); break; }
            default: break;
        }
    }

    std::unique_ptr<Transport> transport_;
    FrameParser parser_;
    sim::Rng rng_{7};
    std::deque<Timed> tx_q_, rx_q_;
    std::deque<Sent> sent_times_;
    std::vector<uint8_t> pending_;
    double now_ = 0;
};

}  // namespace sc::link
