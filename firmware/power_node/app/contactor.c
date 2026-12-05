// Main power on/off, pre-charge if needed.
// Module: #19   Milestone: M5
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "contactor.h"

//========================================================
// HELPERS
//========================================================

static uint32_t contactor_elapsed_ms(uint32_t now_ms, uint32_t start_ms)
{
    return now_ms - start_ms;
}

static void contactor_set_state(contactor_t *c, contactor_state_t new_state, uint32_t now_ms)
{
    c->state = new_state;
    c->state_entered_ms = now_ms; // this is the only place where state_entered_ms is updated
}

static void contactor_set_fault(contactor_t *c, contactor_fault_t fault, uint32_t now_ms)
{
    if (c->fault == CONTACTOR_FAULT_NONE)
    {
        c->fault = fault; // latch the first fault that occurs
    }
    contactor_set_state(c, CONTACTOR_STATE_FAULT, now_ms);
}

static bool contactor_precharge_done(const contactor_t *c, const contactor_inputs_t *in)
{
    // ensure v_pack is a valid value
    if (in->v_pack < c->cfg.v_pack_min)
    {
        return false;
    }
    
    // check if V_bus is >= 95% of V_pack
    return (in->v_bus >= c->cfg.precharge_complete_ratio * in->v_pack);
}

//========================================================
// CORE
//========================================================

void contactor_init(contactor_t *c, const contactor_config_t *cfg) // status OPEN, fault NONE ---> next step ---> outputs both coils off
{
    c->cfg = *cfg;
    c->state = CONTACTOR_STATE_OPEN;
    c->fault = CONTACTOR_FAULT_NONE;
    c->state_entered_ms = 0;
}

void contactor_update(contactor_t *c, const contactor_inputs_t *in, contactor_cmd_t cmd, uint32_t now_ms, contactor_outputs_t *out) 
{
    // contactor engine ---> call at a fixed rate (1 kHz) ---> update outputs based on inputs, state, and command

    // first check: OPEN always wins ---> turn off both coils immediately

    if (cmd == CONTACTOR_CMD_OPEN && c->state != CONTACTOR_STATE_FAULT && c->state != CONTACTOR_STATE_OPEN)
    {
        contactor_set_state(c, CONTACTOR_STATE_OPEN, now_ms);
    }

    switch (c->state)
    {
        case CONTACTOR_STATE_OPEN:
            
            // both coils off
            out->k1_coil = false;
            out->k2_coil = false;

            // if aux contact still shows that its closed for longer than K1's release time ---> contact must be WELDED --> FAULT: WELDED
            if (in->k1_aux_closed && (c->cfg.k1_release_max_time_ms < contactor_elapsed_ms(now_ms, c->state_entered_ms)))
            {
                contactor_set_fault(c, CONTACTOR_FAULT_WELDED, now_ms);
                break;
            }
            
            if (cmd == CONTACTOR_CMD_CLOSE) // move on to next state: PRECHARGING
            {
                contactor_set_state(c, CONTACTOR_STATE_PRECHARGING, now_ms);
                break;
            }

            break;
        
        case CONTACTOR_STATE_PRECHARGING:

            // set outputs
            out->k1_coil = false;
            out->k2_coil = true;

            // check to see how long it take v_bus to reach 95% of v_pack:
            if (contactor_precharge_done(c, in)) 
            {
                if (contactor_elapsed_ms(now_ms, c->state_entered_ms) < c->cfg.precharge_min_time_ms) // too fast
                {
                    // reaching precharge value faster than the min precharge time ---> nothing is connected or bus sense is broken
                    contactor_set_fault(c, CONTACTOR_FAULT_PRECHARGE_TOO_FAST, now_ms);
                    break;
                }
                else if (contactor_elapsed_ms(now_ms, c->state_entered_ms) > c->cfg.precharge_timeout_ms) // timeout --> precharge took too long
                {
                    contactor_set_fault(c, CONTACTOR_FAULT_PRECHARGE_TIMEOUT, now_ms);
                    break;
                }
                else // if precharge is reached within expected time period move on to next state
                {
                    contactor_set_state(c, CONTACTOR_STATE_HANDOVER, now_ms);
                    break;
                }
            }
            else if (contactor_elapsed_ms(now_ms, c->state_entered_ms) > c->cfg.precharge_timeout_ms) // didnt reach 95% level and timeout
            {
                contactor_set_fault(c, CONTACTOR_FAULT_PRECHARGE_TIMEOUT, now_ms);
                break;
            }
            
            break;

        case CONTACTOR_STATE_HANDOVER:

            // turn on both coils
            out->k1_coil = true;
            out->k2_coil = true;

            // check to see if k1's max operating time has passed:
            if (contactor_elapsed_ms(now_ms, c->state_entered_ms) > c->cfg.k1_operate_max_time_ms)
            {
                if (in->k1_aux_closed == true) // aux is closed --> all good we can move on
                {
                    contactor_set_state(c, CONTACTOR_STATE_CLOSED, now_ms);
                    break;
                }
                else // aux is not closed even after being commanded --> FAULT
                {
                    contactor_set_fault(c, CONTACTOR_FAULT_FAILED_TO_CLOSE, now_ms);
                    break;
                }
            }

            break;

        case CONTACTOR_STATE_CLOSED:

            out->k1_coil = true;
            out->k2_coil = false;

            // if K1 is open when it should be closed --> FAULT
            if (in->k1_aux_closed == false)
            {
                contactor_set_fault(c, CONTACTOR_FAULT_FAILED_TO_CLOSE, now_ms);
                break;
            }

            break;

        case CONTACTOR_STATE_FAULT:

            // turn off both coils while fault is not cleared
            out->k1_coil = false;
            out->k2_coil = false;

            break;

        default:
            
            // by default keep both coils off
            out->k1_coil = false;
            out->k2_coil = false;

            break;
    }

    // after going through switch --> set output state/fault
    out->state = c->state;
    out->fault = c->fault;
}

bool contactor_clear_fault(contactor_t *c, const contactor_inputs_t *in, uint32_t now_ms) // only if aux reads open ---> OPEN -> true, else false
{
    if (c->fault != CONTACTOR_FAULT_NONE)
    {
        if (!in->k1_aux_closed)
        {
            c->fault = CONTACTOR_FAULT_NONE;
            contactor_set_state(c, CONTACTOR_STATE_OPEN, now_ms);
            return true;
        }
    }
    return false;
}

contactor_state_t contactor_get_state(const contactor_t *c)
{
    return c->state;
}

contactor_fault_t contactor_get_fault(const contactor_t *c)
{
    return c->fault;
}