#pragma once
#include "FreeRTOS.h"
typedef void* StreamBufferHandle_t;
inline StreamBufferHandle_t xStreamBufferCreate(size_t, size_t) { return (void*)1; }
inline size_t xStreamBufferSend(StreamBufferHandle_t, const void*, size_t n, TickType_t) { return n; }
inline size_t xStreamBufferReceive(StreamBufferHandle_t, void*, size_t, TickType_t) { return 0; }
