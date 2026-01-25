#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include "same70q21.h"
#include "sys_init.h"
#include "uart.h"
#include "timer.h"
#include "switch.h"
#include "encoder.h"

#define BUADRATE 115200
// #define EN_SW  1
// #define ENCODER_TEST 1
#define UART_LOGS 1

stepper_config stepper1 = {
  .step_pin = STEP_PIN,
  .dir_pin = DIR_PIN,
  .en_pin = ENABLE_PIN,
  .port_instance = PIOB,
  .timer_instance = TIMER0
};

stepper_config stepper2 = {
  .step_pin = M2_STEP_PIN,
  .dir_pin = M2_DIR_PIN,
  .en_pin = M2_EN_PIN,
  .port_instance = PIOD,
  .timer_instance = TIMER1
};

hx711_pio_config hx711 = {
  .hx711_dout_pin = HX711_DOUT_PIN,
  .hx711_sck_pin = HX711_SCK_PIN,
  .pio_instance = PIOA
};

#ifdef EN_SW
lock_state_t motor_sw_state = LOCK_STATE_INVALID;
lock_state_t previous_sw_state = LOCK_STATE_INVALID;

sw_config lock_stat = {
  .sw1 = MOTOR_LOCK_PIN,
  .sw2 = MOTOR_UNLOCK_PIN,
  .pio_instance = PB2
};
#endif

int main(void){
  sys_init();
  uart_init(BUADRATE);
  stepper_init(&stepper1);
  stepper_init(&stepper2);
#ifdef EN_SW
  switch_init(&lock_stat);
#endif
  encoder_init();
  load_cell_init(&hx711);

#ifdef STEPPER_TEST_PIN
  // Test mode: Initialize pins but do not run motor
  uart_print_debug("\r\n========================================\r\n");
  uart_print_debug("STEPPER MOTOR EN/DIR SIGNAL TEST MODE\r\n");
  uart_print_debug("Motor is NOT connected - testing control signals only\r\n");
  uart_print_debug("========================================\r\n");
  
  delay_ms(1000);
  
  // Test 1: Basic EN/DIR sequence
  uart_print_debug("\r\nTest 1: EN/DIR Signal Sequence\r\n");
  stepper_test_en_dir_sequence();
  
  delay_ms(1000);
  
  // Test 2: EN signal toggling (1 second intervals for 5 seconds)
  uart_print_debug("\r\nTest 2: EN Signal Toggle Test\r\n");
  stepper_test_en_toggle(5000, 1000);
  
  delay_ms(1000);
  
  // Test 3: DIR signal toggling (500ms intervals for 4 seconds)
  uart_print_debug("\r\nTest 3: DIR Signal Toggle Test\r\n");
  stepper_test_dir_toggle(4000, 500);
  
  delay_ms(1000);
  
  uart_print_debug("\r\n========================================\r\n");
  uart_print_debug("ALL EN/DIR TESTS COMPLETE\r\n");
  uart_print_debug("Signals can now be monitored with oscilloscope:\r\n");
  uart_print_debug("  EN (Enable):   PB13\r\n");
  uart_print_debug("  DIR (Direction): PB1\r\n");
  uart_print_debug("========================================\r\n\r\n");
  
  // Hold in main loop and monitor
  while(1) {
    delay_ms(1000);
  }
  
#else
  stepper_set_frequency(&stepper1, 1);
  stepper_set_frequency(&stepper2, 5);
  stepper_set_amplitude(&stepper1, 2);
  stepper_set_amplitude(&stepper2, 2);
  stepper_set_direction(&stepper1, true);
  stepper_set_direction(&stepper2, true);

#ifndef EN_SW
  stepper_enable(&stepper1);
  stepper_start(&stepper1);

  stepper_enable(&stepper2);
  stepper_start(&stepper2);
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
        sw_stop_stepper(&(stepper2->step_control));
        stepper_stop(&stepper2);
        break;

      case LOCK_STATE_LOCKED:
        /*  Disable the motor */
        sw_stop_stepper(&(stepper2->step_control));
        stepper_stop(&stepper2);
        break;

      case LOCK_STATE_UNLOCKED:
        sw_start_stepper(&(stepper2->step_control));
        stepper_enable(&stepper2);
        break;
      }

      previous_sw_state = motor_sw_state;
    }

    if (motor_sw_state == LOCK_STATE_UNLOCKED)
    {
      encoder_update();
      load_cell_update(&hx711);
      uart_send_binary_data();
    }

    delay_ms(200);
  }
#else

  while (1) {
    encoder_update();
    load_cell_update(&hx711);

#ifdef UART_LOGS
    uart_send_binary_data(&stepper1);
#endif /* UART_LOGS */

    //encoder_test_print_state();
    delay_ms(200);
  }
#endif
#endif // TEST_EN_DIR_SIGNALS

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