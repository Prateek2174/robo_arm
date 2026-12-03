// Current sensing API.
// Module: #3   Milestone: M1-M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef CURRENT_SENSE_H
#define CURRENT_SENSE_H

#include <stdint.h>
#include <stdbool.h>
#include "foc_math.h"

// ADC raw counts range: 0 - 4095

typedef enum {
    CURRENT_SENSE_PHASE_A = 0,
    CURRENT_SENSE_PHASE_B,
    CURRENT_SENSE_PHASE_C,
    CURRENT_SENSE_PHASE_COUNT
} current_sense_phase_t;

typedef struct {
    uint32_t sum[CURRENT_SENSE_PHASE_COUNT];
    uint32_t count[CURRENT_SENSE_PHASE_COUNT];
} current_sense_offset_acc_t;

void current_sense_offset_reset(current_sense_offset_acc_t *acc);
void current_sense_offset_add(current_sense_offset_acc_t *acc, current_sense_phase_t phase, uint16_t raw);
bool current_sense_offset_finish(const current_sense_offset_acc_t *acc, uint16_t min_samples, float offset_out[CURRENT_SENSE_PHASE_COUNT]); 
// false = too few samples / outside window
// on failure offset_out is untouched and returns false
float current_sense_count_to_amps(uint16_t raw, float offset_counts); //I = -(raw - offset) * k
float current_sense_count_to_vbus(uint16_t raw);
current_sense_phase_t current_sense_pick_skipped_phase(float duty_a, float duty_b, float duty_c); // ---> phase
abc_t current_sense_reconstruct(abc_t measured, current_sense_phase_t skipped_phase);
// only 2 ADC so only 2 can be sampled at once and the highest duty one has the shortest window so the most noise (hardest to sample), also
// only 2 are required since the 3 sum to zero ---> calc the 3rd using the 2 sampled

#endif // CURRENT_SENSE_H