#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include "same70q21.h"
#include "sys_init.h"
#include "uart.h"
#include "timer.h"
#include "switch.h"
#include "encoder.h"

#define BUADRATE  115200
//#define EN_SW  1
//#define ENCODER_TEST 1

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
    //uart_send_binary_data();
    encoder_test_print_state();
    delay_ms(200);
  }
#endif
#ifdef ENCODER_TEST
  /*  Test 1: Simulate 1 fulll rotation clockwise */
  encoder_test_simulate_rotation(1024, true);
  uart_print_debug("Aftert 1CW rotation: \r\n");
  encoder_test_print_state();

  /*  Test 2: Reset via Z channel */
  encoder.position = 0;
  encoder.position_degrees = 0;
  uart_print_debug("After reset:\r\n");
  encoder_test_print_state();

  /*  Test 3: Simulate 512 pulses CCW (half rotation) */
  encoder_test_simulate_rotation(512, false);
  uart_print_debug("After 512 CCW pulses: \r\n");
  encoder_test_print_state();

  while(1){
    delay_ms(1000);
  }
#endif
}