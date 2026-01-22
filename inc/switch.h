#ifndef __SWITCH_H__
#define __SWITCH_H__

/*  Set motor lock and unlock pin
    PB02 Motor lock Pin
    PB03 Motor unlock pin
*/
#include <stdint.h>
#include "stepper_control.h"

#define MOTOR_LOCK_PIN PB02
#define MOTOR_UNLOCK_PIN PB03

#define PB02 2
#define PB03 3

#define DEBOUNCE_DELAY_MS 50

typedef enum
{
  LOCK_STATE_INVALID,
  LOCK_STATE_LOCKED,
  LOCK_STATE_UNLOCKED,
} lock_state_t;

typedef struct
{
  lock_state_t record_state;
  lock_state_t stable_state;
  uint32_t last_changed_time;
} switch_debounce_t;

typedef struct{
  uint32_t sw1;
  uint32_t sw2;
  Pio *pio_instance;
} sw_config;

void switch_init(sw_config *sw_instance);
lock_state_t read_switch_state(sw_config *sw_pin_config);
lock_state_t read_switch_state_debounced(sw_config *sw_pin_config);

void sw_stop_stepper(stepper_control_t *stepper_control);
void sw_start_stepper(stepper_control_t *stepper_control);

#endif