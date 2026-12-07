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

// IIR ---> Infinite Impulse Response
//     ---> y_new = y_old + alpha*(x - y_old)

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
    float v_critical_enter; // 19.2 V (3.2 V/cell)

    uint32_t t_change_state_ms; // the time required for the voltage to be stable below a threshold for a state change

    float capacity_mah;         // mAh
    float i_rest;           // |I| below this threshold = at rest (~C/50)

    uint32_t rest_ms;       // amount of rest/delay needed before trusting OCV
    
    float v_min_plausible;          // below this voltage ---> sensor fault
    float v_max_plausible;          // ~27 V
    float max_mismatch_fraction;    // the difference between V_pack measurements: adc_pack (through the G431 ADC) --- vs --- ina226_bus_reg (which should agree)
    float i_overcurrent;            // A, polled overcurrent limit

    uint8_t cell_count;     // 6

    const battery_monitor_ocv_point_t *ocv;
    size_t ocv_len;
} battery_monitor_config_t; // filled from params

typedef struct {
    uint16_t adc_pack;  // ADC count value, 16 bit oversampled
    uint16_t adc_bus;
    int16_t ina226_current_reg; //
    uint16_t ina226_bus_reg;    //
    bool ina226_ok;             // flag for when I2C read succeeded and we have fresh data
    bool ina226_alert;          // ALERT pin (shunt over limit)
} battery_monitor_hal_data_t; // this struct will be filled with data from HAL

typedef struct {
    float v_pack_fast;
    float v_bus_fast;
    float v_pack_slow;
    float i_pack;
    float v_load_compensated;
    float soc_percent;
    battery_monitor_state_t state;
    bool sensor_fault;              // implausible reading
    bool overcurrent;
} battery_monitor_out_t;

typedef struct {
    battery_monitor_config_t cfg;
    battery_monitor_out_t out;

    bool filters_loaded;    //
    uint32_t warn_since_ms;
    uint32_t critical_since_ms;
    bool warn_timer;            // true = timer is running
    bool critical_timer;        
    bool critical_latched;
    int64_t charge_mams;        // mA * ms used since last seed ????????????????????
    float soc_0_percent;        // % at last OCV seed
    bool soc_seeded;
    uint32_t rest_since_ms;
    bool resting;
    uint32_t last_ms;        
} battery_monitor_t;

bool battery_monitor_init(battery_monitor_t *bm, const battery_monitor_config_t *cfg);  // false = error invalid cgf
void battery_monitor_reset(battery_monitor_t *bm);
float battery_monitor_count_to_volts(uint16_t raw, float v_per_count); // ADC [counts] ---> voltage
float battery_monitor_ina226_current(int16_t reg, float i_lsb);
float battery_monitor_ina226_v_bus(uint16_t reg);
uint16_t battery_monitor_ina226_calibration(float i_lsb, float r_shunt); // the value that will be written to INA226's calibration reg (addr 0x05)
float battery_monitor_alpha_from_tau(float Ts_s, float tau_s); // Ts / (tau + Ts)
float battery_monitor_iir(float y, float x, float alpha); // y_new = y_old + alpha*(x - y_old)
float battery_monitor_compensate(float v, float i_a, float r_internal); // V + I*R_internal (pack internal resistance)
battery_monitor_state_t battery_monitor_state_update(battery_monitor_t *bm, float v_comp, uint32_t now_ms);
float battery_monitor_soc_from_ocv(const battery_monitor_ocv_point_t *ocv, size_t len, float v_cell);
void battery_monitor_coulomb_update(battery_monitor_t *bm, float i, uint32_t now_ms);
float battery_monitor_soc_percent(const battery_monitor_t *bm);
bool battery_monitor_plausible(const battery_monitor_t *bm, float v_adc, float v_ina226, bool ina226_ok);
void battery_monitor_update(battery_monitor_t *bm, const battery_monitor_hal_data_t *hal, uint32_t now_ms); // 100 Hz
const battery_monitor_out_t *battery_monitor_get(const battery_monitor_t *bm);

#endif // BATTERY_MONITOR_H