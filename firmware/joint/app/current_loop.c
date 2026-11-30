// d/q current control + voltage-circle limit.
// Module: #7   Milestone: M1-M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "current_loop.h"
#include <math.h>

#define PI_F 3.14159265f

bool current_loop_init(const current_loop_config_t *cfg, current_loop_t *loop)
{
    if (cfg->Ts == 0.0f)
    {
        return false;
    }

    loop->v_margin = cfg->v_margin;
    loop->Ts = cfg->Ts;

    // create pi_controller_configs for the init
    pi_controller_config_t pi_cfg;
    //  the gains will be set in current_loop_set_motor
    pi_cfg.Ki = 0.0f;
    pi_cfg.Kp = 0.0f;
    //  limits will be set in current_loop_update
    pi_cfg.u_max = 0.0f;
    pi_cfg.u_min = 0.0f;

    pi_cfg.Ts = cfg->Ts;

    // initialize both PI controllers

    pi_controller_init(&loop->d_pi_controller, &pi_cfg);
    pi_controller_init(&loop->q_pi_controller, &pi_cfg);

    // set the motor
    bool is_valid;
    is_valid = current_loop_set_motor(loop, cfg->R, cfg->L, cfg->bandwidth_Hz);

    current_loop_reset(loop);

    return is_valid;
}

void current_loop_reset(current_loop_t *loop)
{
    // reset both PI controllers

    pi_controller_reset(&loop->d_pi_controller);
    pi_controller_reset(&loop->q_pi_controller);
}

bool current_loop_set_motor(current_loop_t *loop, float R, float L, float bandwidth_Hz)
{
    float limit = (1.0f / (10.0f * loop->Ts));

    if (bandwidth_Hz > 0.0f && bandwidth_Hz < limit) // ensure stable motor with a valid bandwidth
    {
        // turn motor values ---> gains
        float omega_c = 2.0f * PI_F * bandwidth_Hz;
        
        // Set d controller gains
        loop->d_pi_controller.Ki = omega_c * R;
        loop->d_pi_controller.Kp = omega_c * L;

        // Set q controller gains
        loop->q_pi_controller.Ki = omega_c * R;
        loop->q_pi_controller.Kp = omega_c * L;

        loop->L = L;
        loop->lamda = 0.0f;

        return true;
    }

    return false;
}

void current_loop_update(current_loop_t *loop, const dq_t *i_ref, const dq_t *i_measured, float v_bus, float omega_e, dq_t *v_out)
{
    // runs every 50 us in ADC interrupt
    // converts: current targets ---> voltage command

    // find voltage limit
    float v_max = loop->v_margin * v_bus / sqrtf(3.0f);

    // get errors for both axis
    float d_err = i_ref->d - i_measured->d;
    float q_err = i_ref->q - i_measured->q;


    // feedforward
    float ff_d = -1.0f * omega_e * loop->L * i_measured->q;
    float ff_q = omega_e * (loop->L * i_measured->d + loop->lamda);

    // d-axis is handled first to prevent i_d from drifting

    // total output must be within +/- V_max so set controller limits:
    pi_controller_set_limits(&loop->d_pi_controller, -1.0f * v_max - ff_d, v_max - ff_d);
    float v_d = pi_controller_update(&loop->d_pi_controller, d_err) + ff_d;
    
    // q-axis

    // find the v_max for the q axis:
    float vq_max = sqrtf(fmaxf(0, v_max*v_max - v_d*v_d));
    pi_controller_set_limits(&loop->q_pi_controller, -1.0f * vq_max - ff_q, vq_max - ff_q);
    float v_q = pi_controller_update(&loop->q_pi_controller, q_err) + ff_q;

    // set v_out with v_d and v_q
    v_out->d = v_d;
    v_out->q = v_q;
}