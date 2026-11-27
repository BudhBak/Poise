#pragma once
// Software extension of a 16-bit quadrature counter (GPT166 = belt-B encoder in the SG_AXES = 2 build) to a
// signed 32-bit position. Portable (no Arduino headers) so the SAME code is used by the firmware
// (ra4m1_registers.h) and by the native stress test (firmware/sim/planar_stress.cpp, verify_planar.py P13).
//
// Each update adds the signed 16-bit difference of successive raw readings. This is exact while the true
// motion between two updates is within [-32768, +32767] counts; at 60,000 counts/m and one update per 2 ms
// tick that is 273 m/s, far above VEL_FAULT (0.5 m/s = 60 counts per tick). Beyond it the difference aliases
// by 65536 counts; P13 demonstrates both the exact region and the aliasing boundary.
#include <stdint.h>

struct Enc16Extender {
    uint16_t last = 0;
    int32_t acc = 0;

    void reset(uint16_t raw_now = 0) { last = raw_now; acc = 0; }

    int32_t update(uint16_t raw) {
        // Modular difference first (uint16 arithmetic), then reinterpret as signed 16-bit.
        const uint16_t d = (uint16_t)(raw - last);
        acc += (d & 0x8000u) ? (int32_t)d - 65536 : (int32_t)d;
        last = raw;
        return acc;
    }
};
