// 3-phase center-aligned PWM, dead-time, ADC trigger.
// Module: #2   Milestone: M1-M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "pwm.h"

float pwm_clamp_duty(const pwm_config_t *cfg, float duty)
{

} // TODO: need to decide how to handle NaN

uint16_t pwm_duty_to_ccr(const pwm_config_t *cfg, float duty)
{
    
} // clamp ---> scale to 0...arr