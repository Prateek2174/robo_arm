// Contactor API.
// Module: #19   Milestone: M5
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef CONTACTOR_H
#define CONTACTOR_H

#include <stdbool.h>
#include <stdint.h>

// this module drives K1 (main contactor) and K2 (precharge relay) --> runs the close sequence

// 1. power_state ---> OPEN / CLOSE ---> contactor decides coil order
// 2. close sequence:
//    - K2 on ---> bus charges through R_precharge
//    - V_bus >= 95% of V_pack ---> K1 on (overlaping with K2 on)
//    - after K1 max operating time ---> check aux, K2 off
// 3. OPEN always wins --> turn off K1 and K2 immediately
// 4. FAULT latches ---> 

// operate/operating time ---> delay from energizing the coil until the contacts are fully closed

typedef enum {
    CONTACTOR_CMD_OPEN = 0,
    CONTACTOR_CMD_CLOSE
} contactor_cmd_t;

typedef enum {
    CONTACTOR_STATE_OPEN = 0,       // K1 off, K2 off
    CONTACTOR_STATE_PRECHARGING,    // K1 off, K2 on
    CONTACTOR_STATE_HANDOVER,       // K1 on, K2 on
    CONTACTOR_STATE_CLOSED,         // K1 on, K2 off
    CONTACTOR_STATE_FAULT           // K1 off, K2 off, fault latched
} contactor_state_t;

typedef enum {
    CONTACTOR_FAULT_NONE = 0,
    CONTACTOR_FAULT_PRECHARGE_TIMEOUT,   // V_bus never reached 95% ---> short or load is too heavy
    CONTACTOR_FAULT_PRECHARGE_TOO_FAST,  // reached 95% faster than possible ---> either there is no load or bad bus sense/reading
    CONTACTOR_FAULT_FAILED_TO_CLOSE,     // K1 commanded on but aux contactor feedback never closed (or dropped out while closed)
    CONTACTOR_FAULT_WELDED               // K1 commanded off but aux is still closed
} contactor_fault_t;

typedef struct {
    uint32_t precharge_timeout_ms;   // max time to reach 95% of V_pack (about 5 tau)
    uint32_t precharge_min_time_ms;  // faster than this == PRECHARGE_TOO_FAST fault
    uint32_t k1_operate_max_time_ms; // datasheet operate time + margin = overlap (about 50)
    uint32_t k1_release_max_time_ms; // datasheet release time + margin, to check weld
    float precharge_complete_ratio;  // set to 0.95f --> 95%
    float v_pack_min;
} contactor_config_t;

typedef struct {    // these values need to be measured every step/loop
    float v_pack;   // V, upstream of K1
    float v_bus;    // V, downstream of K1
    bool k1_aux_closed; // aux contactor ---> true = K1 mains closed
} contactor_inputs_t;

typedef struct {    // decided during each step/loop
    bool k1_coil;   // true = energize K1 coil
    bool k2_coil;   // true = energize K2 coil
    contactor_state_t state;  // current state of the contactor
    contactor_fault_t fault;  // current fault of the contactor
} contactor_outputs_t;

typedef struct {
    contactor_config_t cfg;
    contactor_state_t state;
    contactor_fault_t fault;    // first fault that occurred, latched until reset
    uint32_t state_entered_ms;  // timestamp when the current state was entered for timer measurement
} contactor_t;

void contactor_init(contactor_t *c, const contactor_config_t *cfg); // status OPEN, fault NONE ---> next step ---> outputs both coils off

void contactor_update(contactor_t *c, const contactor_inputs_t *in, contactor_cmd_t cmd, uint32_t now_ms, contactor_outputs_t *out); 

bool contactor_clear_fault(contactor_t *c, const contactor_inputs_t *in, uint32_t now_ms); // only if aux reads open ---> OPEN -> true, else false

contactor_state_t contactor_get_state(const contactor_t *c);
contactor_fault_t contactor_get_fault(const contactor_t *c);

#endif // CONTACTOR_H
