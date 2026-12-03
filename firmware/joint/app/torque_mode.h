// Torque/impedance API.
// Module: #9   Milestone: M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef TORQUE_MODE_H
#define TORQUE_MODE_H

#include <stdbool.h>
#include "motion_control.h" // needed for motion_control_feedback_t

// Torque ---> current

// Using: LA8308 KV90

// this module programs the joint to behave like a spring of stiffness K (Nm/rad), damping B (Nms/rad) and
// a preload tau_ff --- attached at theta_ref

// SATURATION LIMITS:

// 1. tau_clamp (+/- tau_max) --- set from the gearbox's strength
// 2. i_q clamp (in current_loop)
// 3. voltage circle (in current_loop)

// to avoid instant torque spikes, maybe ramp theta_ref through trajectory or limit the spring term

// b > K·Ts/2 + |B|

typedef struct {
    float kt;           // motor torque constant (Nm/A) = 8.27 / KV = 8.27 / 90 = 0.0919 Nm/A
    float gear_ratio;   // N (should be 9 for J2 and J3)
    float efficiency;   // eta
    float torque_max;   // tau_max (Nm) --- set from the gearbox's strength
    float iq_max;       // A clamp (in current_loop)
    float K_max;        // Nm/rad --- commanded spring stiffness limit
    float B_max;        // Nms/rad --- commanded damping limit
} torque_mode_config_t;

typedef struct {
    float theta_ref;    // rad
    float omega_ref;    // rad/s
    float tau_ff;       // Nm (gravity - spring, from host/user)
    float K;            // Nm/rad (spring stiffness, from host/user)
    float B;            // Nms/rad (damping, from host/user)
} torque_mode_impedance_cmd_t; // written by CAN --> read by 5 kHz loop

typedef struct {
    torque_mode_config_t cfg;
    torque_mode_impedance_cmd_t cmd;
    float nm_per_amp; // torque constant (Nm/A) output side ---> N x eta x kt, computed in initialization
    bool saturated;
} torque_mode_t;

bool torque_mode_init(torque_mode_t *tm, const torque_mode_config_t *cfg);
void torque_mode_reset(torque_mode_t *tm);
float torque_mode_torque_to_iq(torque_mode_t *tm, float tau_out);
float torque_mode_iq_to_torque(const torque_mode_t *tm, float i_q);
bool torque_mode_set_impedance(torque_mode_t *tm, const torque_mode_impedance_cmd_t *cmd);
float torque_mode_impedance_update(torque_mode_t *tm, const motion_control_feedback_t *fb);
bool torque_mode_is_saturated(const torque_mode_t *tm);

#endif // TORQUE_MODE_H
