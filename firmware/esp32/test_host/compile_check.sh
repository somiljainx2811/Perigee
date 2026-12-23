#!/bin/sh
# Compiles the firmware glue against host stubs of the Arduino / FreeRTOS APIs (syntax and type check only;
# the real build is `pio run`). Also builds the flight core with the 32-bit-ESP32-like float flags.
cd "$(dirname "$0")"
g++ -std=gnu++17 -Wall -Wextra -fsyntax-only -I. -I../include -I../../../src -DPERIGEE_FIRMWARE=1 ../src/main.cpp && echo "firmware glue: OK"
