#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include "same70q21.h"
#include "sys_init.h"
#include "uart.h"
#include "timer.h"
#include "switch.h"

#define BUADRATE  115200
//#define EN_SW  1

#ifdef EN_SW
lock_state_t motor_sw_state = LOCK_STATE_INVALID;
lock_state_t previous_sw_state = LOCK_STATE_INVALID;
#endif

int main(void){
  sys_init();
  uart_init(BUADRATE);

  stepper_init();
  switch_init();
  encoder_init();
  load_cell_init();

  stepper_set_frequency(1);
  stepper_set_amplitude(2);
  stepper_set_direction(true);
#ifndef EN_SW
  stepper_enable();
  stepper_start();
#endif

#ifdef EN_SW
  while (1)
  {
    motor_sw_state = read_switch_state_debounced();
    
    if (previous_sw_state != motor_sw_state)
    {
      switch (motor_sw_state)
      {
      case LOCK_STATE_INVALID:
        /* Have some sort of log here  */
        sw_stop_stepper();
        stepper_stop();
        break;

      case LOCK_STATE_LOCKED:
        /*  Disable the motor */
        sw_stop_stepper();
        stepper_stop();
        break;

      case LOCK_STATE_UNLOCKED:
        sw_start_stepper();
        stepper_enable();
        break;
      }

      previous_sw_state = motor_sw_state;
    }

    if (motor_sw_state == LOCK_STATE_UNLOCKED)
    {
      encoder_update();
      load_cell_update();
      uart_send_binary_data();
    }

    delay_ms(200);
  }
#else
  while (1) {
    encoder_update();
    load_cell_update();
    uart_send_binary_data();
    delay_ms(200);
  }
#endif
}