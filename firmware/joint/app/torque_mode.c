// Torque command -> i_q; impedance mode (stiffness + damping).
// Module: #9   Milestone: M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "torque_mode.h"
#include <math.h>

bool torque_mode_init(torque_mode_t *tm, const torque_mode_config_t *cfg)
{
    // ensure config values are valid
    if (cfg->kt <= 0.0f || cfg->gear_ratio <= 0.0f || cfg->efficiency <= 0.0f || cfg->torque_max <= 0.0f || cfg->iq_max <= 0.0f || cfg->K_max < 0.0f || cfg->B_max < 0.0f)
    {
        return false;
    }

    tm->cfg = *cfg;

    // compute torque constant of the motor ---> N x eta x kt
    tm->nm_per_amp = tm->cfg.gear_ratio * tm->cfg.efficiency * tm->cfg.kt;

    torque_mode_reset(tm);

    return true;
}

void torque_mode_reset(torque_mode_t *tm)
{
    // called on FAULT, when leaving RUNNING and at boot
    tm->cmd.theta_ref = 0.0f;
    tm->cmd.omega_ref = 0.0f;
    tm->cmd.tau_ff = 0.0f;
    tm->cmd.K = 0.0f;
    tm->cmd.B = 0.0f;

    tm->saturated = false;
}

float torque_mode_torque_to_iq(torque_mode_t *tm, float tau_out)
{
    // make sure torque is finite
    if (!isfinite(tau_out))
    {
        tm->saturated = true;
        return 0.0f;
    }

    // tau_max clamp to ensure valid torque command ---> i_q (A) for current loop
    if (tau_out > tm->cfg.torque_max)
    {
        tau_out = tm->cfg.torque_max;
        tm->saturated = true;
    }
    else if (tau_out < -tm->cfg.torque_max)
    {
        tau_out = -tm->cfg.torque_max;
        tm->saturated = true;
    }
    else
    {
        tm->saturated = false;
    }

    // convert torque ---> i_q (A) for current loop

    float i_q = tau_out / tm->nm_per_amp;

    // clamp to i_q_max

    if (i_q > tm->cfg.iq_max)
    {
        i_q = tm->cfg.iq_max;
        tm->saturated = true;
    }
    else if (i_q < -tm->cfg.iq_max)
    {
        i_q = -tm->cfg.iq_max;
        tm->saturated = true;
    }
    else
    {
        tm->saturated = false;
    }

    return i_q;
}

float torque_mode_iq_to_torque(const torque_mode_t *tm, float i_q) // to report what torque is being applied to the joint
{
    // convert i_q (A) ---> torque (Nm)

    float tau_out = i_q * tm->nm_per_amp;

    return tau_out;
}

bool torque_mode_set_impedance(torque_mode_t *tm, const torque_mode_impedance_cmd_t *cmd)
{
    // set the impedance command from CAN

    if (cmd->K < 0.0f || cmd->K > tm->cfg.K_max || cmd->B < 0.0f || cmd->B > tm->cfg.B_max)
    {
        return false;
    }

    // also check theta_ref, omega_ref, tau_ff
    if (cmd->tau_ff < -tm->cfg.torque_max || cmd->tau_ff > tm->cfg.torque_max || !isfinite(cmd->theta_ref) || !isfinite(cmd->omega_ref) || !isfinite(cmd->tau_ff) || !isfinite(cmd->K) || !isfinite(cmd->B))
    {
        return false;
    }

    tm->cmd = *cmd;

    return true;
}

float torque_mode_impedance_update(torque_mode_t *tm, const motion_control_feedback_t *fb)
{
    // compute the torque output from the impedance command and the feedback

    float tau_out = tm->cmd.tau_ff + tm->cmd.K * (tm->cmd.theta_ref - fb->theta) + tm->cmd.B * (tm->cmd.omega_ref - fb->omega);

    return tau_out;
}

bool torque_mode_is_saturated(const torque_mode_t *tm)
{
    return tm->saturated;
}