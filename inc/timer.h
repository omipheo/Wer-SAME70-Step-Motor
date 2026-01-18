#ifndef __TIMER_H__
#define __TIMER_H__

#include <stdint.h>
#include <same70q21.h>
#include "component/tc.h"
#include "stepper_control.h"

// SAME70 Timer Configuration
// TC0 Channel 0, MCK = 150MHz
#define TIMER_FREQUENCY_HZ 18750000 // Actual timer frequency: MCK/8 = 150MHz/8 = 18.75MHz
#define TIMER_PRESCALER 8           // SAME70 TC prescaler (MCK/8 = 18.75MHz)

void timer_interrupt_handler(void);
void timer_init(void);
void timer_set_period(uint32_t period);
void timer_start(void);
void timer_stop(void);
void delay_us(uint32_t us);

/*  Misc  */
uint32_t millis(void);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

#endif