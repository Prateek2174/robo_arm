// Injected ADC, offset calibration, scaling to amps, bus voltage.
// Module: #3   Milestone: M1-M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "current_sense.h"

void current_sense_offset_reset(current_sense_offset_acc_t *acc)
{

}

void current_sense_offset_add(current_sense_offset_acc_t *acc, current_sense_phase_t phase, uint32_t raw)
{

}

bool current_sense_offset_finish(const current_sense_offset_acc_t *acc, uint32_t min_samples, float offset_out[3])
{

} //false = too few samples / outside window

float current_sense_cnt_to_amps(uint16_t raw, float offset_counts) //I = -(raw - offset) * k
{
    
}

float current_sense_cnt_to_vbus(uint16_t raw)
{

}