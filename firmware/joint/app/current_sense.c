// Injected ADC, offset calibration, scaling to amps, bus voltage.
// Module: #3   Milestone: M1-M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "current_sense.h"
#include "board_config.h"
#include <math.h>

static const float K = ADC_VREF / (ADC_TOTAL_STEPS * CSA_GAIN * R_SHUNT_OHM);

//========================================================
// OFFSET
//========================================================

// using the following 3 functions to calc offset
// at boot with PWM off there is not current flowing so the ADC channel reads at that moment is 
// the channels ZERO point. ---> collect many readings (offset_add) at that point to avg them (offset_finish)

void current_sense_offset_reset(current_sense_offset_acc_t *acc)
{
    // clear the struct 

    for (uint8_t i = 0; i < CURRENT_SENSE_PHASE_COUNT; i++)
    {
        acc->count[i] = 0;
        acc->sum[i] = 0;
    }
}

void current_sense_offset_add(current_sense_offset_acc_t *acc, current_sense_phase_t phase, uint16_t raw)
{
    // record 1 ADC reading for 1 phase so phases don't need equal number of samples

    if (phase < CURRENT_SENSE_PHASE_COUNT)
    {
        acc->sum[phase] += raw;
        acc->count[phase]++;
    }
    
    // check to ensure not to read bad phase value --> >= 3 since only 3 phases
}

bool current_sense_offset_finish(const current_sense_offset_acc_t *acc, uint16_t min_samples, float offset_out[CURRENT_SENSE_PHASE_COUNT])
{
    // turn the tally into avg ---> decide if the avg is appropriate
    float avg[CURRENT_SENSE_PHASE_COUNT];

    for (uint8_t i = 0; i < CURRENT_SENSE_PHASE_COUNT; i++)
    {
        if (acc->count[i] < min_samples)
        {
            return false;
        }
        else
        {
            avg[i] = (float)acc->sum[i] / (float)acc->count[i];

            if (avg[i] > CSA_OFFSET_MAX || avg[i] < CSA_OFFSET_MIN)
            {
                return false;
            }
        }
    }
    
    for (uint8_t i = 0; i < CURRENT_SENSE_PHASE_COUNT; i++)
    {
        offset_out[i] = avg[i];
    }

    return true; // only return true if all 3 phases pass
}

//========================================================
// CORE
//========================================================

float current_sense_count_to_amps(uint16_t raw, float offset_counts) // ---> amps
{
    // convert an ADC reading --> phase current

    // General formula: I = (ADC_read / ADC_max) * V_ref / (R_shunt * Gain)

    float i;
    i = (float)raw - (float)offset_counts;
    i *= K;

    // check to see if a sign flip is required

    if (CSA_INVERTING)
    {
        i = -1.0f * i;
    }

    return i;
}

float current_sense_count_to_vbus(uint16_t raw) // ---> volts
{
    // get battery voltage from PA0 divider:

    float vbus = (raw * ADC_VREF / ADC_TOTAL_STEPS) * VBUS_DIV_RATIO;
    return vbus;
}

current_sense_phase_t current_sense_pick_skipped_phase(float duty_a, float duty_b, float duty_c) // ---> phase
{
    // before each PWM cycle ---> choose which phase to NOT measure

    float duty_max = fmaxf(duty_a, duty_b);
    duty_max = fmaxf(duty_max, duty_c);

    // go in order of lowest index first

    if (duty_max == duty_a)
    {
        return CURRENT_SENSE_PHASE_A;
    }
    else if (duty_max == duty_b)
    {
        return CURRENT_SENSE_PHASE_B;
    }
    else
    {
        return CURRENT_SENSE_PHASE_C;
    }
    
}

abc_t current_sense_reconstruct(abc_t measured, current_sense_phase_t skipped_phase)
{
    // generate the 3 currents required for ---> clarke()

    if (skipped_phase == CURRENT_SENSE_PHASE_A)
    {
        measured.a = -1.0f * (measured.b + measured.c);
    }
    else if (skipped_phase == CURRENT_SENSE_PHASE_B)
    {
        measured.b = -1.0f * (measured.a + measured.c);
    }
    else
    {
        measured.c = -1.0f * (measured.a + measured.b);
    }
    
    return measured;
}
