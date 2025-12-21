#ifndef __SYS_INIT_H__
#define __SYS_INIT_H__

#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include "same70q21.h"

void sys_init(void);
void watchdog_disable(void);
void clock_init(void);
void pio_init(void);
void dwt_init(void);

void Systick_init(void);
void Systick_en(void);

#endif