// Signal conditioning: PT1 low-pass, Biquad Notch, RC & brushed motor deadband.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float y;
    float alpha;
} pt1_t;

void  pt1_init(pt1_t *f, float hz_cutoff, float dt);
void  pt1_set_cutoff(pt1_t *f, float hz_cutoff, float dt);
void  pt1_reset(pt1_t *f, float val);
float pt1_update(pt1_t *f, float x);

typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float x1, x2;
    float y1, y2;
    bool  bypass;
} biquad_notch_t;

void  notch_init(biquad_notch_t *n, float center_hz, float bandwidth_hz, float sample_hz);
void  notch_reset(biquad_notch_t *n);
float notch_update(biquad_notch_t *n, float x);

// Applies symmetric deadband around 0 while preserving smooth continuity.
int16_t apply_deadband_rc(int16_t centered, int16_t deadband);

// Maps linear mixer demand (0..max_out) to brushed MOSFET duty (idle_min..max_out)
// so coreless motors overcome static friction + gate threshold smoothly (RESEARCH §1.3).
uint16_t motor_deadband_comp(uint16_t demand, uint16_t idle_min, uint16_t max_out);
