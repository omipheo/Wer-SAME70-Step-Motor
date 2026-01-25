#ifndef __DM556T_DRIVER_H__
#define __DM556T_DRIVER_H__

#include <stdint.h>
#include <stdbool.h>
#include "same70q21.h"

// DM556T Signal Pin Definitions (Port D)
#define DM556T_PULSE_PIN  22
#define DM556T_DIR_PIN    20
#define DM556T_EN_PIN     21

// Pulse Timing (DM556T Requirements: >2.5us pulse width)
#define MIN_PULSE_WIDTH_US 5 // Safe margin

void dm556t_init(void);
void dm556t_enable(bool enable);
void dm556t_step(bool dir, uint32_t steps, uint32_t step_delay_us);
void dm556t_test_loop(void);

#endif
