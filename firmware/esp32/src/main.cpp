// Perigee - ESP32 flight computer.
//
// The attitude determination, guidance, control, FDIR and protocol handling are all in the shared
// `sc::FlightNode` (src/core). This file only provides what is specific to the ESP32:
//
//   uart_rx_task  (core 0, prio 6)  moves bytes from the UART into a FreeRTOS stream buffer
//   fsw_task      (core 1, prio 5)  feeds the node, runs the GNC step per sensor frame, writes replies
//   monitor_task  (core 0, prio 1)  heartbeat LED, heap statistics, non-volatile command counter
//
// Data flow (hardware-in-the-loop):  laptop simulator --SENSOR--> UART --> stream buffer --> fsw_task
//                                    fsw_task --ACTUATOR / TELEMETRY / EVENT / ACK--> UART --> laptop
#include <Arduino.h>
#include <Preferences.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>

#include "core/flight_node.h"
#include "key.h"

#ifndef PERIGEE_SERIAL
#define PERIGEE_SERIAL Serial
#endif

static constexpr uint32_t kBaud = 921600;
static constexpr int kLedPin = 2;

static StreamBufferHandle_t g_rx = nullptr;
static Preferences g_prefs;
static volatile uint32_t g_counter_dirty = 0;

static uint32_t MicrosFn() { return static_cast<uint32_t>(esp_timer_get_time()); }

static void UartWrite(void*, const uint8_t* d, size_t n) { PERIGEE_SERIAL.write(d, n); }

static sc::FlightNode g_node(&UartWrite, nullptr);

// ---------------------------------------------------------------------------------------------
static void uart_rx_task(void*) {
    uint8_t buf[256];
    for (;;) {
        int avail = PERIGEE_SERIAL.available();
        if (avail <= 0) { vTaskDelay(1); continue; }   // 1 tick = 1 ms
        size_t n = PERIGEE_SERIAL.readBytes(buf, static_cast<size_t>(avail) > sizeof(buf) ? sizeof(buf) : static_cast<size_t>(avail));
        if (n) xStreamBufferSend(g_rx, buf, n, 0);     // overflow drops bytes; the CRC / COBS framing resynchronises
    }
}

static void fsw_task(void*) {
    uint8_t buf[256];
    uint32_t last_counter = g_node.fsw.last_counter();
    for (;;) {
        size_t n = xStreamBufferReceive(g_rx, buf, sizeof(buf), pdMS_TO_TICKS(10));
        uint32_t now = millis();
        if (n) g_node.OnBytes(buf, n, now);
        g_node.Poll(now);
        if (g_node.fsw.last_counter() != last_counter) { last_counter = g_node.fsw.last_counter(); g_counter_dirty = last_counter; }
    }
}

static void monitor_task(void*) {
    uint32_t saved = 0;
    for (;;) {
        digitalWrite(kLedPin, !digitalRead(kLedPin));
        g_node.heap_free = ESP.getFreeHeap();
        // Persist the anti-replay counter (rate limited to protect the flash). After a reboot, commands with
        // an older counter are still rejected.
        uint32_t d = g_counter_dirty;
        if (d != saved) { g_prefs.putUInt("cmdctr", d); saved = d; }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void setup() {
    pinMode(kLedPin, OUTPUT);
    PERIGEE_SERIAL.setRxBufferSize(2048);
    PERIGEE_SERIAL.begin(kBaud);
    PERIGEE_SERIAL.setDebugOutput(false);
    g_rx = xStreamBufferCreate(2048, 1);

    g_prefs.begin("perigee", false);
    sc::FswParams p;
    std::memcpy(p.key, kPerigeeKey, sizeof(p.key));
    g_node.Begin(p, millis(), &MicrosFn);
    g_node.fsw.set_last_counter(g_prefs.getUInt("cmdctr", 0));
    g_counter_dirty = g_node.fsw.last_counter();

    xTaskCreatePinnedToCore(uart_rx_task, "uart_rx", 3072, nullptr, 6, nullptr, 0);
    xTaskCreatePinnedToCore(fsw_task, "fsw", 8192, nullptr, 5, nullptr, 1);
    xTaskCreatePinnedToCore(monitor_task, "monitor", 3072, nullptr, 1, nullptr, 0);
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }   // everything runs in the tasks above
