
#include <stdint.h>
#include <stdbool.h>
#include "same70q21.h"
#include "switch.h"
#include "pio_config.h"
#include "timer.h"
#include "instance/piob.h"

static switch_debounce_t debounce = {
    .record_state = LOCK_STATE_INVALID,
    .stable_state = LOCK_STATE_INVALID,
    .last_changed_time = 0
};

void switch_init(sw_config *sw_pin_config)
{

  PIO_PinSetInput(sw_pin_config->pio_instance, sw_pin_config->sw1);
  PIO_PinSetInput(sw_pin_config->pio_instance, sw_pin_config->sw2);

  PIO_PinSetPullUp(sw_pin_config->pio_instance, sw_pin_config->sw1);
  PIO_PinSetPullUp(sw_pin_config->pio_instance, sw_pin_config->sw2);
}

lock_state_t read_switch_state(sw_config *sw_pin_config)
{
  uint32_t motor_lock_pin = PIO_PinGet(sw_pin_config->pio_instance, sw_pin_config->sw1);
  uint32_t motor_unlock_pin = PIO_PinGet(sw_pin_config->pio_instance, sw_pin_config->sw2);

  /*  If switch is open expect 1 (pull-up)  */
  if (motor_lock_pin)
  {
    /* handle the lock part */
    if (motor_unlock_pin)
    {
      return LOCK_STATE_INVALID;
    }
    return LOCK_STATE_UNLOCKED;
  }
  else
  {
    /* handle the unlock part */
    if (motor_unlock_pin)
    {
      return LOCK_STATE_LOCKED;
    }
    return LOCK_STATE_INVALID;
  }

  return LOCK_STATE_INVALID;
}

/*  Implement switch debouncing  */
lock_state_t read_switch_state_debounced(sw_config *sw_pin_config)
{
  lock_state_t raw_state = read_switch_state(sw_pin_config);
  uint32_t current_time = millis();

  if (raw_state != debounce.record_state)
  {
    debounce.record_state = raw_state;
    debounce.last_changed_time = current_time;

    return debounce.stable_state;
  }

  /*  Handle the overflow */
  int32_t time_elapsed = (int32_t)(current_time - debounce.last_changed_time);

  if (time_elapsed >= DEBOUNCE_DELAY_MS)
  {
    debounce.stable_state = raw_state;
  }

  return debounce.stable_state;
}

extern stepper_control_t stepper;

void sw_stop_stepper(stepper_control_t *stepper_control){
  /*  Can only be executed in priviledge mode */
  __disable_irq();
  if (stepper_control->running)
  {
    stepper_control->running = false;
  }
  if(stepper_control->enabled){
    stepper_control->enabled = false;
  }
  __enable_irq();
}

void sw_start_stepper(stepper_control_t *stepper_control){
  /*  Can only be executed in priviledge mode */
  __disable_irq();
  if (!stepper_control->enabled)
  {
    stepper_control->enabled = true;
  }
  __enable_irq();
}