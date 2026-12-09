// ADC interrupt -> current loop; timer interrupt -> slow loops.
// Module: #15   Milestone: M2
// TODO: implement (see robot-arm-todo.md for the 'done when' criteria).

#include "isr.h"

//========================================================
// HANDLERS
//========================================================

void ADC1_2_IRQHandler(void);
void TIM6_DAC_IRQHandler(void);

//========================================================
// HELPERS
//========================================================

static inline void fast_loop(void); //

static inline void slow_loop(void);

//========================================================
// CORE
//========================================================

void isr_init(void)
{

} // DWT enable, NVIC priorities, debug pin -- enables nothing

void isr_start(void) // enable TIM6 IRQm then the ADC injected IRQ
{

}

void isr_reset_stats(void)
{

}

void isr_get_stats(isr_stats_t *stats)
{

}