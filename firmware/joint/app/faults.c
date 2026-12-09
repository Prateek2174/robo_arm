// Fault detection, responses, latching, watchdog feeding.
// Module: #10   Milestone: M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "faults.h"
#include <stdatomic.h>
#include <stddef.h>
#include <math.h>

//========================================================
// PRIVATE FAULT STATE STRUCT
//========================================================

typedef struct {
    faults_config_t cfg;
    faults_hooks_t hooks;
    _Atomic uint32_t active;        // bitfield representing each fault, when set -> that fault is active (simpler than an array)
    _Atomic uint32_t latched;       // same as active
    _Atomic uint32_t unreported;    // latched faults yet to be sent over CAN
    int16_t fault_data[FAULT_COUNT];
    uint16_t i_max_count;           // bad samples in a row
    uint16_t v_max_count;
    uint16_t v_min_count;
    uint16_t encoder_count;
    _Atomic uint32_t isr_ticks;     // ++ each check_fast ---> loop_healthy uses this var
    faults_response_t applied;
} faults_t;

static faults_t joint_faults; // main struct

static const faults_response_t id_to_response[FAULT_COUNT] = {
    [FAULT_ID_OVERCURRENT]      = FAULT_RESPONSE_STO,
    [FAULT_ID_OVERVOLTAGE]      = FAULT_RESPONSE_PHASE_SHORT,  
    [FAULT_ID_UNDERVOLTAGE]     = FAULT_RESPONSE_PHASE_SHORT,  
    [FAULT_ID_OVERTEMP]         = FAULT_RESPONSE_HOLD,          
    [FAULT_ID_ENCODER]          = FAULT_RESPONSE_PHASE_SHORT,   
    [FAULT_ID_HALL_INVALID]     = FAULT_RESPONSE_PHASE_SHORT,      
    [FAULT_ID_DMS_CMD_TIMEOUT]  = FAULT_RESPONSE_HOLD,   
    [FAULT_ID_CAN_BUS_OFF]      = FAULT_RESPONSE_HOLD,       
    [FAULT_ID_ESTOP]            = FAULT_RESPONSE_STO,    
    [FAULT_ID_POSITION_LIMIT]   = FAULT_RESPONSE_HOLD, 
    [FAULT_ID_CURRENT_OFFSET]   = FAULT_RESPONSE_STO,    
    [FAULT_ID_CALIBRATION]      = FAULT_RESPONSE_STO,      
    [FAULT_ID_WATCHDOG_RESET]   = FAULT_RESPONSE_STO
};

//========================================================
// HELPERS
//========================================================

static void faults_apply(faults_response_t response)
{
    // ensure the applied response is the strictest 
    if (response > joint_faults.applied)
    {
        // call the appropriate hook for the new response
        if (response == FAULT_RESPONSE_PHASE_SHORT)
        {
            joint_faults.hooks.phase_short(); 
            joint_faults.applied = response;
        }
        else if (response == FAULT_RESPONSE_STO)
        {
            joint_faults.hooks.sto();
            joint_faults.applied = response;
        }
    }
}

static void faults_set_latch(faults_id_t id, int16_t fault_data)
{
    if (id < FAULT_COUNT) // just in case the id is invalid
    {
        uint32_t old_latched;
        old_latched = atomic_fetch_or(&joint_faults.latched, FAULT_BIT(id));

        // check to see if that bit was already latched --> is this the first occurrence of this fault
        if ((old_latched & FAULT_BIT(id)) == 0)
        {
            // save relevant data and flag it to be sent over CAN
            joint_faults.fault_data[id] = fault_data;
            atomic_fetch_or(&joint_faults.unreported, FAULT_BIT(id));
        }
        faults_apply(id_to_response[id]);
    }
}

static void faults_update(faults_id_t id, bool fault_tripped, int16_t fault_data)
{
    if (fault_tripped) // if it was a fault -> counter incremented
    {
        // set the relevant fault bit in active and then latch
        atomic_fetch_or(&joint_faults.active, FAULT_BIT(id));
        faults_set_latch(id, fault_data); // fault_data should be the overcurrent value
    }
    else
    {
        // clear active 
        atomic_fetch_and(&joint_faults.active, ~FAULT_BIT(id));
    }
}

static bool faults_debounce_counter(uint16_t *count, bool is_fault, uint16_t bad_sample_max)
{
    // since it counts up bad samples till the specified max but debounces/resets on a good sample
    if (is_fault)
    {
        (*count)++; // increment the relevant sample_counter
        return *count >= bad_sample_max;
    }
    else
    {
        // reset the count due to good sample
        *count = 0;
    }
    
    return false;
}

//========================================================
// CORE
//========================================================

bool faults_init(const faults_config_t *cfg, const faults_hooks_t *hooks)
{
    // make sure ptrs arent NULL, limits are set up appropriately, and samples = 0
    if (cfg == NULL || hooks == NULL || cfg->pos_max < cfg->pos_min || cfg->v_bus_max < cfg->v_bus_min || cfg->v_samples == 0 || cfg->i_max_samples == 0 || cfg->encoder_samples == 0) 
    {
        return false;
    }

    joint_faults.cfg = *cfg;
    joint_faults.hooks = *hooks;

    joint_faults.active = 0;
    joint_faults.applied = 0;
    joint_faults.encoder_count = 0;

    for (uint16_t i = 0; i < FAULT_COUNT; i++)
    {
        joint_faults.fault_data[i] = 0;
    }
    
    joint_faults.i_max_count = 0;
    joint_faults.isr_ticks = 0;
    joint_faults.latched = 0;
    joint_faults.unreported = 0;
    joint_faults.v_max_count = 0;
    joint_faults.v_min_count = 0;

    return true;
} 

faults_response_t faults_check_fast(const faults_fast_input_t *in)
{
    joint_faults.isr_ticks++;
    bool is_fault = false;
    bool result = false;
    
    // check to see if overcurrent has happened in any of the 3 wires --- check ABSOLUTE of current
    
    is_fault = fabsf(in->i_a) > joint_faults.cfg.i_phase_max || fabsf(in->i_b) > joint_faults.cfg.i_phase_max || fabsf(in->i_c) > joint_faults.cfg.i_phase_max;
    result = faults_debounce_counter(&joint_faults.i_max_count, is_fault, joint_faults.cfg.i_max_samples);

    // find the max i_phase to send as fault_data if needed
    float i_phase_fault = 0.0f;

    if (fabsf(i_phase_fault) < fabsf(in->i_a))
    {
        i_phase_fault = in->i_a;
    }
    if (fabsf(i_phase_fault) < fabsf(in->i_b))
    {
        i_phase_fault = in->i_b;
    }
    if (fabsf(i_phase_fault) < fabsf(in->i_c))
    {
        i_phase_fault = in->i_c;
    }

    faults_update(FAULT_ID_OVERCURRENT, result, (int16_t)i_phase_fault);

    // overvoltage check
    is_fault = in->v_bus > joint_faults.cfg.v_bus_max;
    result = faults_debounce_counter(&joint_faults.v_max_count, is_fault, joint_faults.cfg.v_samples);
    faults_update(FAULT_ID_OVERVOLTAGE, result, (int16_t)in->v_bus);

    // undervoltage check
    is_fault = in->v_bus < joint_faults.cfg.v_bus_min;
    result = faults_debounce_counter(&joint_faults.v_min_count, is_fault, joint_faults.cfg.v_samples);
    faults_update(FAULT_ID_UNDERVOLTAGE, result, (int16_t)in->v_bus);

    // encoder check
    is_fault = in->encoder_ok;
    result = faults_debounce_counter(&joint_faults.encoder_count, is_fault, joint_faults.cfg.encoder_samples);
    faults_update(FAULT_ID_ENCODER, result, 0); // ??????????????????????? not sure if there is any relevant data to send here


    // return the worst current fault response
    return faults_get_response();
}

faults_response_t faults_check_slow(const faults_slow_input_t *in)
{
    // check temp


    // check pos


} // 1 kHz TIM6: check temp, dms_cmd_timeout and pos faults

faults_response_t faults_raise(faults_id_t id, int16_t fault_data)
{
    if (id >= FAULT_COUNT)
    {
        return FAULT_RESPONSE_NONE;
    }
    // latch the one off fault:
    faults_set_latch(id, fault_data);
    faults_apply(id_to_response[id]);
    return faults_get_response();
} 

bool faults_clear(void) // clears latched faults
{

} // true = all faults cleared/resolved

uint32_t faults_get_active(void)
{

} // bitmask of FAULT_BIT(id) to get current number of active faults

uint32_t faults_get_latched(void)
{
    return joint_faults.latched;
} // bitmask of FAULT_BIT(id)

faults_response_t faults_get_response(void)
{
    faults_response_t resp = FAULT_RESPONSE_NONE;

    for (uint8_t id = 0; id < FAULT_COUNT; id++)
    {
        // check to see if current id is latched and greater than current resp
        if ((joint_faults.latched & FAULT_BIT(id)) && resp < id_to_response[id])
        {
            resp = id_to_response[id];
        }
    }

    return resp;
}

bool faults_pop_report(faults_id_t *id, int16_t *fault_data) // send unreported/pending faults over CAN
{
    uint32_t temp = atomic_load(&joint_faults.unreported);
    if (temp == 0) 
    {
        return false;
    }

    int lsb = __builtin_ctz(temp); // find the lowest set bit
    atomic_fetch_and(&joint_faults.unreported, ~FAULT_BIT(lsb));
    *id = lsb;
    *fault_data = joint_faults.fault_data[lsb];
    return true;
}

//========================================================
// WATCHDOG
//========================================================

bool faults_loop_healthy(uint32_t expected_ticks)
{
    // lets caller know if the 20 kHz ISR is still running at correct speed within a set tolerance
    uint32_t n = atomic_exchange(&joint_faults.isr_ticks, 0);
    return fabs((int32_t)(n - expected_ticks)) <= joint_faults.cfg.wdg_tolerance;   
}