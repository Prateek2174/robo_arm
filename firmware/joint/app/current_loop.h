// Current loop API.
// Module: #7   Milestone: M1-M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef CURRENT_LOOP_H
#define CURRENT_LOOP_H

#include <stdbool.h>
#include "foc_math.h" // for the dq reference frame
#include "pi_controller.h"

typedef struct {
    float R;            // phase resistance [ohm]
    float L;            // phase inductance [H]
    float bandwidth_Hz; // f_c ---> ~1000
    float Ts;           // 50e-6
    float v_margin;     // ~0.95 of the circle
} current_loop_config_t;

typedef struct {
    float L;
    float lamda;
    float v_margin;
    float Ts;
    pi_controller_t d_pi_controller;
    pi_controller_t q_pi_controller;
} current_loop_t;

// Kp = L * 2pi * bandwidth_Hz
// Ki = R * 2pi * bandwidth_Hz

// V_bus = battery/supply voltage (measured)
// V_max = margin * V_bus / sqrt(3)

// The circle limit: v_d² + v_q² ≤ V_max². Clamp d first, then v_q_max = √(V_max² − v_d²).

bool current_loop_init(const current_loop_config_t *cfg, current_loop_t *loop);
void current_loop_reset(current_loop_t *loop);
bool current_loop_set_motor(current_loop_t *loop, float R, float L, float bandwidth_Hz);
void current_loop_update(current_loop_t *loop, const dq_t *i_ref, const dq_t *i_measured, float v_bus, float omega_e, dq_t *v_out);

#endif // CURRENT_LOOP_H