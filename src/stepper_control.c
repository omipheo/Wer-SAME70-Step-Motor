#include <instance/pioa.h>
#include <instance/piob.h>
#include <stdint.h>
#include "hx711_load_cell.h"
#include "stepper_control.h"
#include "cordic.h"
#include "timer.h"
#include "pio_config.h"
#include "uart.h"

void stepper_init(stepper_config *stepper)
{
  
  PIO_PinSetOutput(stepper->port_instance, stepper->step_pin);
  PIO_PinSetOutput(stepper->port_instance, stepper->dir_pin);
  PIO_PinSetOutput(stepper->port_instance, stepper->en_pin);

  PIO_PinClear(stepper->port_instance, stepper->step_pin);
  PIO_PinSet(stepper->port_instance, stepper->dir_pin);
  PIO_PinClear(stepper->port_instance, stepper->en_pin);

  stepper->step_control.frequency_hz = 1.0f;
  stepper->step_control.amplitude_degrees = DEFAULT_AMPLITUDE_DEGREES;
  stepper->step_control.phase_angle = 0;
  stepper->step_control.rotate_angle = 0;
  stepper->step_control.step_count = 0;
  stepper->step_control.direction = true;
  stepper->step_control.enabled = false;
  stepper->step_control.running = false;
  stepper->step = 0;

  stepper->step_control.total_steps =
      (uint32_t)(stepper->step_control.amplitude_degrees / DEGREES_PER_STEP);
  stepper->degrees_per_step_fixed =
      (uint32_t)((360 * (1 << FIXED_POINT_SHIFT)) / STEPS_PER_REVOLUTION);

  stepper->full_period_limit_fixed = (uint32_t)(PIE * (2 << FIXED_POINT_SHIFT)); // 2π
  stepper->phase_increment_fixed =
      (PIE * (2 << FIXED_POINT_SHIFT)) / (TIMER_INTERRUPTS_PER_QUARTER_PERIOD);

  stepper->amplitude_fixed = degrees_to_fixed(stepper->step_control.amplitude_degrees);
  stepper->actual_position_fixed = 0;

  timer_init(stepper->timer_instance);
}

void stepper_update(stepper_config *stepper)
{
  if (!stepper->step_control.running || !stepper->step_control.enabled)
  {
    return;
  }

  stepper->step_control.phase_angle += stepper->phase_increment_fixed;

  // Wrap phase angle to stay within one complete cycle (0 to 2π)
  if (stepper->step_control.phase_angle >= (uint32_t)stepper->full_period_limit_fixed)
  {
    stepper->step_control.phase_angle -= (uint32_t)stepper->full_period_limit_fixed;

    // Reset step tracking variables for next cycle
    stepper->step_control.step_count = 0;
    stepper->step_control.rotate_angle = 0;
    stepper->step = 0;

    // Reset actual position to match wrapped phase
    // At phase=0, sin(0)=0, so target position should be 0
    stepper->actual_position_fixed = 0;
  }

  // Calculate sine value for current phase (returns value in range -1 to +1 in
  // fixed point)
  int32_t sine_value = cordic_sin_degrees(stepper->step_control.phase_angle);

  // Target position = amplitude * sin(phase)
  int32_t target_position = fixed_multiply(sine_value, stepper->amplitude_fixed);

  // Calculate position error (how far we are from target)
  int32_t position_error = target_position - stepper->actual_position_fixed;

  // Determine direction based on error
  bool move_forward = (position_error >= 0);
  int32_t abs_error = (position_error >= 0) ? position_error : -position_error;

  // Set direction if it changed
  if (move_forward != stepper->step_control.direction)
  {
    stepper->step_control.direction = move_forward;
    if (move_forward)
    {
      PIO_PinSet(stepper->port_instance, stepper->dir_pin);
    }
    else
    {
      PIO_PinClear(stepper->port_instance, stepper->dir_pin);
    }
    delay_us(5); // Small delay for direction setup time
  }

  // Generate ONE step if error exceeds one step threshold
  if (abs_error > stepper->degrees_per_step_fixed)
  {
    // Generate step pulse
    PIO_PinSet(stepper->port_instance, stepper->step_pin);
    delay_us(10);
    PIO_PinClear(stepper->port_instance, stepper->step_pin);
    stepper->step_control.step_count++;

    // Update actual position based on direction
    if (move_forward)
    {
      stepper->actual_position_fixed += stepper->degrees_per_step_fixed;
      stepper->step_control.rotate_angle += stepper->degrees_per_step_fixed;
      stepper->step++;
    }
    else
    {
      stepper->actual_position_fixed -= stepper->degrees_per_step_fixed;
      stepper->step_control.rotate_angle -= stepper->degrees_per_step_fixed;
      stepper->step--;
    }
  }
}

void stepper_set_frequency(stepper_config *stepper, float freq_hz)
{
  stepper_stop(stepper);
  if (freq_hz > MAX_FREQUENCY_HZ)
  {
    freq_hz = MAX_FREQUENCY_HZ;
  }
  if (freq_hz < MIN_FREQUENCY_HZ)
  {
    freq_hz = MIN_FREQUENCY_HZ;
  }

  stepper->step_control.frequency_hz = freq_hz;

  if (freq_hz > 0.0f)
  {
    float interrupt_period_sec =
        1.0f / (freq_hz * TIMER_INTERRUPTS_PER_QUARTER_PERIOD);
    uint32_t timer_period =
        (uint32_t)(interrupt_period_sec * TIMER_FREQUENCY_HZ);

    if (timer_period < 1)
      timer_period = 1;
    if (timer_period > 65535)
      timer_period = 65535;

    timer_set_period(stepper->timer_instance, timer_period);
  }
  stepper_start(stepper);
}

void stepper_set_amplitude(stepper_config *stepper, float amplitude_degrees)
{
  stepper_stop(stepper);
  if (amplitude_degrees > MAX_AMPLITUDE_DEGREES)
  {
    amplitude_degrees = MAX_AMPLITUDE_DEGREES;
  }
  if (amplitude_degrees < MIN_AMPLITUDE_DEGREES)
  {
    amplitude_degrees = MIN_AMPLITUDE_DEGREES;
  }

  stepper->step_control.amplitude_degrees = amplitude_degrees;
  stepper->step_control.total_steps = (uint32_t)(amplitude_degrees / DEGREES_PER_STEP);
  stepper->amplitude_fixed = degrees_to_fixed(stepper->step_control.amplitude_degrees);
  stepper_start(stepper);
}

void stepper_start(stepper_config *stepper)
{
  if (stepper->step_control.enabled && stepper->step_control.frequency_hz > 0.0f)
  {
    stepper->step_control.running = true;
    stepper->step_control.phase_angle = 0;
    stepper->step_control.step_count = 0;
    stepper->step_control.rotate_angle = 0;
    
    // Initialize actual position to zero
    stepper->actual_position_fixed = 0;
    stepper->step = 0;
    timer_start(stepper->timer_instance);
  }
}

bool stepper_stop(stepper_config *stepper)
{
  /* check if the stepper is runing first */
  if(stepper->step_control.running){
    PIO_PinClear(stepper->port_instance, stepper->en_pin);
    timer_stop(stepper->timer_instance);
    return true;
  }
  return false;
}

void stepper_set_direction(stepper_config *stepper, bool direction)
{
  stepper_stop(stepper);
  stepper->step_control.direction = direction;
  if (direction)
  {
    PIO_PinSet(stepper->port_instance, stepper->dir_pin);
  }
  else
  {
    PIO_PinClear(stepper->port_instance, stepper->dir_pin);
  }
  stepper_start(stepper);
}

void stepper_enable(stepper_config *stepper)
{
#ifndef EN_SW
  stepper->step_control.enabled = true;
#endif
  if (stepper->step_control.enabled)
  {
    PIO_PinSet(stepper->port_instance, stepper->en_pin);
    stepper_start(stepper);
  }
}

void stepper_reset_position(stepper_config *stepper)
{
  stepper->step_control.phase_angle = 0;
  stepper->step_control.step_count = 0;
  stepper->step_control.rotate_angle = 0;
  stepper->actual_position_fixed = 0;
  stepper->step = 0;
}

/*  Do not enable the test funtions since it is not modularized */
#ifdef STEPPER_TEST_FN

// ============================================================================
// TEST FUNCTIONS FOR EN AND DIR SIGNALS - NO STEP SIGNAL GENERATION
// ============================================================================
// These functions test the Enable (EN) and Direction (DIR) signals 
// independently without sending any STEP pulses to the motor driver

void stepper_test_en_dir_signals(void)
{
  // Initialize both pins to outputs (should already be done in stepper_init)
  // But ensure they are in a known safe state
  PIO_PinClear(stepper->port_instance, stepper->en_pin); // EN = LOW (Disabled)
  PIO_PinSet(stepper->port_instance, stepper->dir_pin);      // DIR = HIGH (default direction)
  delay_ms(100);
}

/**
 * Test EN signal by toggling it with specified interval
 * @param duration_ms: Total test duration in milliseconds
 * @param interval_ms: Time interval for each EN state (HIGH/LOW) in milliseconds
 * 
 * Example: stepper_test_en_toggle(5000, 500) toggles EN every 500ms for 5 seconds
 */
void stepper_test_en_toggle(uint32_t duration_ms, uint32_t interval_ms)
{
  uint32_t elapsed = 0;
  bool en_state = false;
  
  // Clear DIR to avoid any accidental motor movement
  PIO_PinClear(DIR_PIN);
  delay_ms(50);
  
  uart_print_debug("Starting EN signal test...\r\n");
  uart_print_debug("EN will toggle every ");
  uart_print_debug_number(interval_ms);
  uart_print_debug(" ms for ");
  uart_print_debug_number(duration_ms);
  uart_print_debug(" ms\r\n");
  
  while (elapsed < duration_ms)
  {
    if (en_state)
    {
      PIO_PinSet(ENABLE_PIN);
      uart_print_debug("EN=HIGH (motor enabled)\r\n");
    }
    else
    {
      PIO_PinClear(ENABLE_PIN);
      uart_print_debug("EN=LOW (motor disabled)\r\n");
    }
    
    delay_ms(interval_ms);
    elapsed += interval_ms;
    en_state = !en_state;
  }
  
  // Safety: disable at end
  PIO_PinClear(ENABLE_PIN);
  uart_print_debug("EN test complete. Motor disabled.\r\n");
}

/**
 * Test DIR signal by toggling it with specified interval
 * @param duration_ms: Total test duration in milliseconds
 * @param interval_ms: Time interval for each DIR state in milliseconds
 * 
 * Example: stepper_test_dir_toggle(5000, 1000) toggles DIR every second for 5 seconds
 */
void stepper_test_dir_toggle(uint32_t duration_ms, uint32_t interval_ms)
{
  uint32_t elapsed = 0;
  bool dir_state = false;
  
  // Disable motor during test
  PIO_PinClear(ENABLE_PIN);
  delay_ms(50);
  
  uart_print_debug("Starting DIR signal test...\r\n");
  uart_print_debug("DIR will toggle every ");
  uart_print_debug_number(interval_ms);
  uart_print_debug(" ms for ");
  uart_print_debug_number(duration_ms);
  uart_print_debug(" ms\r\n");
  
  while (elapsed < duration_ms)
  {
    if (dir_state)
    {
      PIO_PinSet(DIR_PIN);
      uart_print_debug("DIR=HIGH\r\n");
    }
    else
    {
      PIO_PinClear(DIR_PIN);
      uart_print_debug("DIR=LOW\r\n");
    }
    
    delay_ms(interval_ms);
    elapsed += interval_ms;
    dir_state = !dir_state;
  }
  
  uart_print_debug("DIR test complete.\r\n");
}

/**
 * Comprehensive sequence test for EN and DIR signals
 * Tests all four combinations:
 * 1. EN=LOW, DIR=LOW
 * 2. EN=LOW, DIR=HIGH
 * 3. EN=HIGH, DIR=LOW
 * 4. EN=HIGH, DIR=HIGH
 */
void stepper_test_en_dir_sequence(void)
{
  uint32_t state_duration = 2000;  // 2 seconds per state
  
  uart_print_debug("\r\n========================================\r\n");
  uart_print_debug("EN/DIR Signal Sequence Test\r\n");
  uart_print_debug("Each state will be held for ");
  uart_print_debug_number(state_duration);
  uart_print_debug(" ms\r\n");
  uart_print_debug("========================================\r\n");
  
  // State 1: EN=LOW, DIR=LOW
  uart_print_debug("\r\n[STATE 1] EN=LOW, DIR=LOW (Disabled, CW)\r\n");
  PIO_PinClear(ENABLE_PIN);
  PIO_PinClear(DIR_PIN);
  delay_ms(state_duration);
  
  // State 2: EN=LOW, DIR=HIGH
  uart_print_debug("[STATE 2] EN=LOW, DIR=HIGH (Disabled, CCW)\r\n");
  PIO_PinClear(ENABLE_PIN);
  PIO_PinSet(DIR_PIN);
  delay_ms(state_duration);
  
  // State 3: EN=HIGH, DIR=LOW
  uart_print_debug("[STATE 3] EN=HIGH, DIR=LOW (Enabled, CW)\r\n");
  PIO_PinSet(ENABLE_PIN);
  PIO_PinClear(DIR_PIN);
  delay_ms(state_duration);
  
  // State 4: EN=HIGH, DIR=HIGH
  uart_print_debug("[STATE 4] EN=HIGH, DIR=HIGH (Enabled, CCW)\r\n");
  PIO_PinSet(ENABLE_PIN);
  PIO_PinSet(DIR_PIN);
  delay_ms(state_duration);
  
  // Return to safe state
  uart_print_debug("\r\n[SAFE STATE] EN=LOW, DIR=HIGH\r\n");
  PIO_PinClear(ENABLE_PIN);
  PIO_PinSet(DIR_PIN);
  delay_ms(500);
  
  uart_print_debug("\r\nEN/DIR Signal Sequence Test Complete\r\n");
  uart_print_debug("========================================\r\n\r\n");
}

#endif/*  STEPPER_TREST_FN  */