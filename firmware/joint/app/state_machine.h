// State machine API.
// Module: #11   Milestone: M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdatomic.h>

//any state can go to fault, even fault itself
//FAULT only exists to IDLE
//rejected request is ignored and returns error so it can be reported over CAN

typedef enum {
    STATE_IDLE = 0,
    STATE_CALIBRATING,  //CALIBRATION -> IDLE 
    STATE_ARMED,        //gates enabled and current loop running at 0 current
    STATE_RUNNING,
    STATE_FAULT,
} joint_state_t;

typedef enum {
    EVENT_NONE = 0,
    EVENT_ARM,                  //IDLE -> ARMED       from a CAN command
    EVENT_DISARM,               //ARMED -> IDLE       from a CAN command
    EVENT_CALIBRATE,            //IDLE -> CALIBRATING from a CAN command
    EVENT_CLEAR_FAULT,          //FAULT -> IDLE
    EVENT_CALIBRATION_DONE,     //CALIBRATING -> IDLE
    EVENT_CALIBRATION_FAILED,   //CALIBRATING -> FAULT
    EVENT_START,                //ARMED -> RUNNING    from a CAN command
    EVENT_STOP,                 //RUNNING -> ARMED    from a CAN command
} joint_event_t;

//if commands stop or something goes wrong -> damp instead of going limp so the arm falls slowly

//ALLOWABLE TRANSITIONS
//RUNNING -> ARMED -> IDLE -----linux only sends those AFTER moving te arm to rest pose

void state_machine_init(void);
joint_state_t state_machine_get_state(void);
bool state_machine_request_event(joint_event_t event);
void state_machine_enter_fault(void);
void state_machine_state_name(joint_state_t state, char *out_name, size_t out_size);

#endif // STATE_MACHINE_H