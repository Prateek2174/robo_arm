// Main power on/off, pre-charge if needed.
// Module: #19   Milestone: M5
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "contactor.h"

//========================================================
// HELPERS
//========================================================

static uint32_t contactor_elapsed_ms(uint32_t now_ms, uint32_t start_ms)
{
    // handle rollover of the 32-bit ms counter
    if (now_ms >= start_ms)
    {
        return now_ms - start_ms;
    }
    else
    {
        return (UINT32_MAX - start_ms) + now_ms + 1;
    }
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
    // check if V_bus is >= 95% of V_pack
    return (in->v_bus >= 0.95f * in->v_pack);
}

//========================================================
// CORE
//========================================================

void contactor_init(contactor_t *c, const contactor_config_t *cfg) // status OPEN, fault NONE ---> next step ---> outputs both coils off
{
    c->state = CONTACTOR_STATE_OPEN;
    c->fault = CONTACTOR_FAULT_NONE;
    c->state_entered_ms = 0;
}

void contactor_update(contactor_t *c, const contactor_inputs_t *in, contactor_cmd_t cmd, uint32_t now_ms, contactor_outputs_t *out) 
{
    // contactor engine ---> call at a fixed rate (1 kHz) ---> update outputs based on inputs, state, and command

    // first check: OPEN always wins ---> turn off both coils immediately

    if (cmd == CONTACTOR_CMD_OPEN && c->state != CONTACTOR_STATE_FAULT)
    {
        contactor_set_state(c, CONTACTOR_STATE_OPEN, now_ms);
    }

    switch (c->state)
    {
        case CONTACTOR_STATE_OPEN:
            
            // both coils off
            
            // if aux contact still shows that its closed for longer than K1's release time ---> contact must be WELDED --> FAULT: WELDED
            
            if (cmd == CONTACTOR_CMD_CLOSE) // move on to next state: PRECHARGING
            {
                c->state = CONTACTOR_STATE_PRECHARGING;
            }

            break;
        
        case CONTACTOR_STATE_PRECHARGING:
            // handle precharging state logic
            break;

        case CONTACTOR_STATE_HANDOVER:
            // handle handover state logic
            break;

        case CONTACTOR_STATE_CLOSED:
            // handle closed state logic
            break;

        case CONTACTOR_STATE_FAULT:
            // handle fault state logic
            break;

        default:
            break;
    }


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