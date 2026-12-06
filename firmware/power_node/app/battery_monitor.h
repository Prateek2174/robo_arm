// Battery monitor API.
// Module: #19   Milestone: M5
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef BATTERY_MONITOR_H
#define BATTERY_MONITOR_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// Pack ---> volts, amps, SoC, low-battery level

// Using: 6S Li-ion (25.2 V full, 21.6 V nominal), INA226 + 1 mOhm shunt (high side),
// 100k/12k dividers on V_pack and V_bus (ADC1, 256x oversampling >> 4 = 16-bit)

// V_pack (INA226)    ---> thresholds + SoC (precise, ~0.1%)
// V_pack/V_bus (ADC) ---> pre-charge 95% check (matched dividers, ratio cancels gain error)

// V_comp = V + I * R_int  (I > 0 = discharging) --- R_int set LOW on purpose (errs toward warning early)
// 1 mAh = 3.6e6 mA*ms

typedef enum {
    BATTERY_MONITOR_STATE_OK = 0,
    BATTERY_MONITOR_STATE_WARN,
    BATTERY_MONITOR_STATE_CRITICAL // stay here till init (power cycle / charge)
} battery_monitor_state_t; 

typedef struct {
    float v_cell;       // voltage per cell (rested)
    float soc_percent;  // state of charge expressed as %
} battery_monitor_ocv_point_t;  // open circuit voltage --- the battery's voltage when the robot isn't drawing current from it
                                // PURPOSE: the voltage measured while robot runs is dropped by its load, so we need true voltage without load

typedef struct {
    float v_per_count_pack; // 
    float v_per_count_bus;  // = V / count
    float i_lsb;            // = A / bit = 

    float alpha_fast;       // 
    float alpha_slow;       // 

    float r_internal;       // pack internal resistance ---> set low 
    float v_warn_enter;     // 20.4 V (3.4 V/cell) -- voltage at which to enter the WARN state
    float v_warn_exit;      // 20.7 V
    
} battery_monitor_config_t; // filled from params

typedef struct {

} battery_monitor_hal_data_t; // this struct will be filled with data from HAL

typedef struct {

} battery_monitor_out_t;

typedef struct {

} battery_monitor_t;

#endif // BATTERY_MONITOR_H
