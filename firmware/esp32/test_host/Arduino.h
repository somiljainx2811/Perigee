#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <chrono>
inline uint32_t millis() { using namespace std::chrono; return (uint32_t)duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count(); }
#define OUTPUT 1
inline void pinMode(int, int) {}
inline int digitalRead(int) { return 0; }
inline void digitalWrite(int, int) {}
struct HardwareSerialStub {
    void setRxBufferSize(size_t) {}
    void begin(unsigned long) {}
    void setDebugOutput(bool) {}
    int available() { return 0; }
    size_t readBytes(uint8_t*, size_t) { return 0; }
    size_t write(const uint8_t*, size_t n) { return n; }
};
static HardwareSerialStub Serial;
struct EspStub { uint32_t getFreeHeap() { return 123456; } };
static EspStub ESP;
