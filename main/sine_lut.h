// sine_lut.h
#pragma once
#include <math.h>

#define LUT_SIZE 60

static uint8_t sine_LUT[LUT_SIZE];

static void init_sine_lut() {
    for (int i = 0; i < LUT_SIZE; i++) {

        float normalized = 0.5f * (sinf((2*M_PI*i)/LUT_SIZE) + 1.0f);
        sine_LUT[i] = (uint8_t)(normalized * 100.0f);  
        // duty final: 0–100%
    }
}
