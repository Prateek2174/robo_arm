// E-stop API.
// Module: #19 #21   Milestone: M5
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#ifndef ESTOP_H
#define ESTOP_H

#include <stdbool.h>
#include <stdint.h>

// 0x0: estop active

typedef struct {
    uint8_t press_samples;          // consecutive pressed samples to trip (3 consecutive samples)
    uint32_t release_stable_ms;     // released this period before rearming is allowed (100)
    uint32_t broadcast_period_ms;   // broadcast/repeat 0x0 while active (100)
} estop_config_t;



#endif // ESTOP_H