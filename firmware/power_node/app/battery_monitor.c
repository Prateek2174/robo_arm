// Pack voltage and current via ADC; low-battery levels.
// Module: #19   Milestone: M5
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "battery_monitor.h"

bool battery_monitor_init(battery_monitor_t *bm, const battery_monitor_config_t *cfg)  // false = error invalid cgf
{
    bm->cfg = *cfg;
    bm->out.state = BATTERY_MONITOR_STATE_OK; // set state to OK during init
    bm->
}

void battery_monitor_reset(battery_monitor_t *bm)
{

}

float battery_monitor_count_to_volts(uint16_t raw, float v_per_count) // ADC [counts] ---> voltage
{

}

float battery_monitor_ina226_current(int16_t reg, float i_lsb)
{

}

float battery_monitor_ina226_v_bus(uint16_t reg)
{

}

uint16_t battery_monitor_ina226_calibration(float i_lsb, float r_shunt) // the value that will be written to INA226's calibration reg (addr 0x05)
{

}

float battery_monitor_alpha_from_tau(float Ts_s, float tau_s) // Ts / (tau + Ts)
{

}

float battery_monitor_iir(float y, float x, float alpha) // y_new = y_old + alpha*(x - y_old)
{

}

float battery_monitor_compensate(float v, float i_a, float r_internal) // V + I*R_internal (pack internal resistance)
{

}

battery_monitor_state_t battery_monitor_state_update(battery_monitor_t *bm, float v_comp, uint32_t now_ms)
{

}

float battery_monitor_soc_from_ocv(const battery_monitor_ocv_point_t *ocv, size_t len, float v_cell)
{

}

void battery_monitor_coulomb_update(battery_monitor_t *bm, float i, uint32_t now_ms)
{

}

float battery_monitor_soc_percent(const battery_monitor_t *bm)
{

}

bool battery_monitor_plausible(const battery_monitor_t *bm, float v_adc, float v_ina226, bool ina226_ok)
{

}

void battery_monitor_update(battery_monitor_t *bm, const battery_monitor_hal_data_t *hal, uint32_t now_ms) // 100 Hz
{

}

const battery_monitor_out_t *battery_monitor_get(const battery_monitor_t *bm)
{

}