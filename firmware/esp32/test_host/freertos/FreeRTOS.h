#pragma once
#include <cstddef>
#include <cstdint>
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(x) ((TickType_t)(x))
inline void vTaskDelay(TickType_t) {}
