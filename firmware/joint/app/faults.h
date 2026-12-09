// Fault manager API and fault codes.
// Module: #10   Milestone: M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef FAULTS_H
#define FAULTS_H

#include <stdint.h>
#include <stdbool.h>

// current sense:
// Trap: decide what offset_out holds on failure, and write it down in a header comment. Either leave it untouched or fill it anyway. 
// Whichever you pick, the caller must not arm the motor when this returns false, and that becomes a fault in faults.c.

// the fault functions are called as a step within the normal work across loops in other modules because if faults had its own loop
// there would be a delay/timing mismatch ---> checking for faults within the same period is safer and gives zero delay

// need a list of faults and map them all to their appropriate response required

// Since temp changes slowly and is noisy use a low pass filter to smooth out before taking the sample

// Dead-man switch required: (DMS)
//      - if the PC (ROS 2 on the linux board) stops sending 0x2 cmds ---> the joint will do whatever the last cmd said forever which can be dangerous 
//        depending on current mode: VELOCITY/WHEEL/TORQUE/POSITION
//      - Possible reasons:
//          - linus crashes/freezes
//          - ros node dies
//          - CAN cable is loose
//          - joint's CAN controller goes bus-off
//          - power node reset

//------- FAULT -------------------------------------------------------------------------------- RESPONSE -------//

typedef enum {
    FAULT_ID_OVERCURRENT = 0,   // |i_phase| > i_phase_max                                  ---> STO
    FAULT_ID_OVERVOLTAGE,       // v_bus > v_bus_max                                        ---> PHASE_SHORT (not STO since turning all gates off during overvoltage will cause diodes to conduct -> energy in bus cap -> v_bus goes up)
    FAULT_ID_UNDERVOLTAGE,      // v_bus < v_bus_min                                        ---> PHASE_SHORT
    FAULT_ID_OVERTEMP,          // temp > temp_max                                          ---> HOLD
    FAULT_ID_ENCODER,           // N bad encoder reads in a row                             ---> PHASE_SHORT (since HOLD requires functioning encoder)
    FAULT_ID_HALL_INVALID,      // hall state 000/111 (not possible in a healthy motor)     ---> PHASE_SHORT 
    FAULT_ID_DMS_CMD_TIMEOUT,   // deadman switch timeout for 0x2 cmd from linus (ROS 2)    ---> HOLD (dont sink the arm yet)
    FAULT_ID_CAN_BUS_OFF,       // FDCAN bus-off                                            ---> HOLD
    FAULT_ID_ESTOP,             // 0x0 cmd frame from power node/PC                         ---> STO
    FAULT_ID_POSITION_LIMIT,    // theta outside pos_min/pos_max limits                     ---> HOLD at the limit not current
    FAULT_ID_CURRENT_OFFSET,    // offset calibration out of range                          ---> STO
    FAULT_ID_CALIBRATION,       // encoder/pole calibration failed                          ---> STO
    FAULT_ID_WATCHDOG_RESET,    // IWDGRSTF seen at boot                                    ---> STO
    FAULT_COUNT                 // this should be last --> <= 32 since active and latched hold the data as uint32_t variables
} faults_id_t;

#define FAULT_BIT(id) (1u << (id)) // needed since fault_id's are also used as bitmasks

typedef enum {                  // more critical/important response = bigger number/index
    FAULT_RESPONSE_NONE = 0,
    FAULT_RESPONSE_HOLD,        // control loop holds position --- controlled stop --> then hold with power on
    FAULT_RESPONSE_PHASE_SHORT, // low sides stay on
    FAULT_RESPONSE_STO          // STO = Safe Torque Off --- take away power which causes the motor to coast or arm falls
} faults_response_t;

typedef struct {
    float i_phase_max;          // A (overcurrent)  ---> (I_PHASE_ABS_MAX_A)
    float v_bus_max;            // V (overvoltage)  ---> (VBUS_ABS_MAX_V)
    float v_bus_min;            // V (undervoltage) ---> (VBUS_ABS_MIN_V)
    float temp_max;             // degrees C        ---> (TEMP_ABS_MAX_C)
    float temp_max_hysteresis;  // a range under the max since temp data is noisy --> only cleared when temp falls below (temp_max - temp_max_hysteresis)
    float pos_min;
    float pos_max;

    uint16_t i_max_samples;     // 20 kHz samples in a row over the limit before confirming trip (not sure maybe 1-3?)
    uint16_t v_samples;         // --------------------- CHANGE MAYBE TO --> bad_samples_limit so it makes more sense or threshold
    uint16_t encoder_samples;   // to keep count of bad encoder reads IN A ROW
    uint16_t temp_filter_tau_s; // s, low pass filter time constant for temp (~1s) so no need for samples
    uint32_t dms_cmd_timeout_ms; // [ms] maybe 30-50 = 3-5 missed 100 Hz commands, (DEAD-MAN SWITCH)
    uint16_t wdg_tolerance;     // ADC ISR tick count tolerance to ensure its running at the set speed
} faults_config_t;

typedef struct {    // fn ptrs to be called when certain responses are needed to be handled elsewhere for modularity
    void (*sto)(void);          // SAFE TORQUE OFF ---> turn gates off, should be ISR safe and be able to call twice
    void (*phase_short)(void);  // keep low sides on
} faults_hooks_t;

typedef struct {    // input struct written by ADC ISR each cycle
    float i_a;  
    float i_b;  
    float i_c;
    float v_bus;
    bool encoder_ok;  
} faults_fast_input_t;

typedef struct {    // input struct written by TIM6 every 1 ms
    float temp_c;
    float theta;
    uint32_t ms_since_cmd;  // since last valid 0x2 cmd needed for the deadman switch
    bool running;
} faults_slow_input_t;

bool faults_init(const faults_config_t *cfg, const faults_hooks_t *hooks); // false = cfg/hooks are invalid/bad

faults_response_t faults_check_fast(const faults_fast_input_t *in); // 20 kHz ADC ISR: check overcurrent, overvoltage, undervoltage and encoder faults
faults_response_t faults_check_slow(const faults_slow_input_t *in); // 1 kHz TIM6: check temp, dms_cmd_timeout and pos faults
faults_response_t faults_raise(faults_id_t id, int16_t data); // to raise any one fault if needed

bool faults_clear(void); // true = all faults cleared/resolved
uint32_t faults_get_active(void); // bitmask of FAULT_BIT(id) to get current number of active faults
uint32_t faults_get_latched(void); // bitmask of FAULT_BIT(id)
faults_response_t faults_get_response(void); // returns the worst response of all latched faults
bool faults_pop_report(faults_id_t *id, int16_t *value); // main loop CAN tx: next unsent fault

bool faults_loop_healthy(uint32_t expected_ticks); // 1 kHz TIM6: did check_fast run ~expected times? maybe have a tolerance

#endif // FAULTS_H