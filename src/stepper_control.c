#include <instance/pioa.h>
#include <instance/piob.h>
#include <stdint.h>
#include "hx711_load_cell.h"
#include "stepper_control.h"
#include "cordic.h"
#include "timer.h"
#include "pio_config.h"
#include "uart.h"

static int32_t phase_increment_fixed = 0;
static int32_t amplitude_fixed = 0;
static int32_t degrees_per_step_fixed = 0;
static int32_t full_period_limit_fixed = 0;
static int32_t last_sine_value = 0;
static int32_t step = 0;

stepper_control_t stepper = {
    .frequency_hz = 1.0f,
    .amplitude_degrees = DEFAULT_AMPLITUDE_DEGREES,
    .phase_angle = 0,
    .rotate_angle = 0,
    .step_count = 0,
    .total_steps = 0,
    .direction = true,
    .enabled = false,
    .running = false
};

void stepper_init(void)
{

  PORTA_PinSetOutput(STEP_PIN);
  PORTB_PinSetOutput(DIR_PIN);
  PORTB_PinSetOutput(ENABLE_PIN);

  PORTA_PinClear(STEP_PIN);
  PORTB_PinSet(DIR_PIN);
  PORTB_PinClear(ENABLE_PIN);

  stepper.frequency_hz = 1.0f;
  stepper.amplitude_degrees = DEFAULT_AMPLITUDE_DEGREES;
  stepper.phase_angle = 0;
  stepper.rotate_angle = 0;
  stepper.step_count = 0;
  stepper.direction = true;
  stepper.enabled = false;
  stepper.running = false;
  step = 0;

  stepper.total_steps =
      (uint32_t)(stepper.amplitude_degrees / DEGREES_PER_STEP);
  degrees_per_step_fixed =
      (uint32_t)((360 * (1 << FIXED_POINT_SHIFT)) / STEPS_PER_REVOLUTION);

  full_period_limit_fixed = (uint32_t)(PIE * (2 << FIXED_POINT_SHIFT)); // 2π
  phase_increment_fixed =
      (PIE * (2 << FIXED_POINT_SHIFT)) / (TIMER_INTERRUPTS_PER_QUARTER_PERIOD);

  amplitude_fixed = degrees_to_fixed(stepper.amplitude_degrees);
  last_sine_value = 0;

  timer_init();
}

void stepper_update(void)
{
  if (!stepper.running || !stepper.enabled)
  {
    return;
  }

  stepper.phase_angle += phase_increment_fixed;

  // Wrap phase angle to stay within one complete cycle (0 to 2π)
  if (stepper.phase_angle >= (uint32_t)full_period_limit_fixed)
  {
    stepper.phase_angle -= (uint32_t)full_period_limit_fixed;
    // Reset step tracking variables for next cycle
    stepper.step_count = 0;
    stepper.rotate_angle = 0;
    step = 0;
    // Reset last_sine_value to -amplitude to ensure continuous STEP generation
    // at cycle boundaries. This guarantees position_delta is large enough
    // to generate immediate steps when the sinusoidal restarts from phase=0
    last_sine_value = -amplitude_fixed;
  }

  // Calculate sine value for current phase (returns value in range -1 to +1 in
  // fixed point)
  int32_t sine_value = cordic_sin_degrees(stepper.phase_angle);

  // Target position = amplitude * sin(phase)
  int32_t target_position = fixed_multiply(sine_value, amplitude_fixed);

  // Calculate how much we need to move from last position
  int32_t position_delta = target_position - last_sine_value;

  // Determine direction and number of steps
  bool move_forward = (position_delta >= 0);
  int32_t abs_delta = (position_delta >= 0) ? position_delta : -position_delta;

  // Set direction if it changed
  if (move_forward != stepper.direction)
  {
    stepper.direction = move_forward;
    if (move_forward)
    {
      PORTB_PinSet(DIR_PIN);
    }
    else
    {
      PORTB_PinClear(DIR_PIN);
    }
    delay_us(5); // Small delay for direction setup time
    
    // Reset last_sine_value when direction changes to ensure continuous STEP generation
    // This prevents a gap when the sinusoidal transitions from forward to backward motion
    last_sine_value = -amplitude_fixed;
  }

  // Generate steps for the delta movement
  while (abs_delta > degrees_per_step_fixed)
  {
    PORTA_PinSet(STEP_PIN);
    delay_us(10);
    PORTA_PinClear(STEP_PIN);
    stepper.step_count++;

    if (move_forward)
    {
      stepper.rotate_angle += degrees_per_step_fixed;
      step++;
    }
    else
    {
      stepper.rotate_angle -= degrees_per_step_fixed;
      step--;
    }

    abs_delta -= degrees_per_step_fixed;
    last_sine_value = target_position;
  }
}

void stepper_set_frequency(float frequency_hz)
{
  stepper_stop();
  if (frequency_hz > MAX_FREQUENCY_HZ)
  {
    frequency_hz = MAX_FREQUENCY_HZ;
  }
  if (frequency_hz < MIN_FREQUENCY_HZ)
  {
    frequency_hz = MIN_FREQUENCY_HZ;
  }

  stepper.frequency_hz = frequency_hz;

  if (frequency_hz > 0.0f)
  {
    float interrupt_period_sec =
        1.0f / (frequency_hz * TIMER_INTERRUPTS_PER_QUARTER_PERIOD);
    uint32_t timer_period =
        (uint32_t)(interrupt_period_sec * TIMER_FREQUENCY_HZ);

    if (timer_period < 1)
      timer_period = 1;
    if (timer_period > 65535)
      timer_period = 65535;

    timer_set_period(timer_period);
  }
  stepper_start();
}

void stepper_set_amplitude(float amplitude_degrees)
{
  stepper_stop();
  if (amplitude_degrees > MAX_AMPLITUDE_DEGREES)
  {
    amplitude_degrees = MAX_AMPLITUDE_DEGREES;
  }
  if (amplitude_degrees < MIN_AMPLITUDE_DEGREES)
  {
    amplitude_degrees = MIN_AMPLITUDE_DEGREES;
  }

  stepper.amplitude_degrees = amplitude_degrees;
  stepper.total_steps = (uint32_t)(amplitude_degrees / DEGREES_PER_STEP);
  amplitude_fixed = degrees_to_fixed(amplitude_degrees);
  stepper_start();
}

void stepper_start(void)
{
  if (stepper.enabled && stepper.frequency_hz > 0.0f)
  {
    stepper.running = true;
    stepper.phase_angle = 0;
    stepper.step_count = 0;
    stepper.rotate_angle = 0;
    // Initialize last_sine_value to -amplitude to ensure immediate STEP generation
    // This eliminates the startup gap by guaranteeing position_delta is large enough
    // for the first update to generate steps immediately
    last_sine_value = -amplitude_fixed;
    step = 0;
    timer_start();
  }
}

bool stepper_stop(void)
{
  /* check if the stepper is runing first */
  if(stepper.running){
    PORTB_PinClear(ENABLE_PIN);
    timer_stop();
    return true;
  }
  return false;
}

void stepper_set_direction(bool direction)
{
  stepper_stop();
  stepper.direction = direction;
  if (direction)
  {
    PORTB_PinSet(DIR_PIN);
  }
  else
  {
    PORTB_PinClear(DIR_PIN);
  }
  stepper_start();
}

void stepper_enable(void)
{
#ifndef EN_SW
  stepper.enabled = true;
#endif
  if (stepper.enabled)
  {
    PORTB_PinSet(ENABLE_PIN);
    stepper_start();
  }
}

void stepper_reset_position(void)
{
  stepper.phase_angle = 0;
  stepper.step_count = 0;
  stepper.rotate_angle = 0;
  last_sine_value = -amplitude_fixed;
  step = 0;
}

// ============================================================================
// TEST FUNCTIONS FOR EN AND DIR SIGNALS - NO STEP SIGNAL GENERATION
// ============================================================================
// These functions test the Enable (EN) and Direction (DIR) signals 
// independently without sending any STEP pulses to the motor driver

void stepper_test_en_dir_signals(void)
{
  // Initialize both pins to outputs (should already be done in stepper_init)
  // But ensure they are in a known safe state
  PORTB_PinClear(ENABLE_PIN);    // EN = LOW (Disabled)
  PORTB_PinSet(DIR_PIN);          // DIR = HIGH (default direction)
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
  PORTB_PinClear(DIR_PIN);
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
      PORTB_PinSet(ENABLE_PIN);
      uart_print_debug("EN=HIGH (motor enabled)\r\n");
    }
    else
    {
      PORTB_PinClear(ENABLE_PIN);
      uart_print_debug("EN=LOW (motor disabled)\r\n");
    }
    
    delay_ms(interval_ms);
    elapsed += interval_ms;
    en_state = !en_state;
  }
  
  // Safety: disable at end
  PORTB_PinClear(ENABLE_PIN);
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
  PORTB_PinClear(ENABLE_PIN);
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
      PORTB_PinSet(DIR_PIN);
      uart_print_debug("DIR=HIGH\r\n");
    }
    else
    {
      PORTB_PinClear(DIR_PIN);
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
  PORTB_PinClear(ENABLE_PIN);
  PORTB_PinClear(DIR_PIN);
  delay_ms(state_duration);
  
  // State 2: EN=LOW, DIR=HIGH
  uart_print_debug("[STATE 2] EN=LOW, DIR=HIGH (Disabled, CCW)\r\n");
  PORTB_PinClear(ENABLE_PIN);
  PORTB_PinSet(DIR_PIN);
  delay_ms(state_duration);
  
  // State 3: EN=HIGH, DIR=LOW
  uart_print_debug("[STATE 3] EN=HIGH, DIR=LOW (Enabled, CW)\r\n");
  PORTB_PinSet(ENABLE_PIN);
  PORTB_PinClear(DIR_PIN);
  delay_ms(state_duration);
  
  // State 4: EN=HIGH, DIR=HIGH
  uart_print_debug("[STATE 4] EN=HIGH, DIR=HIGH (Enabled, CCW)\r\n");
  PORTB_PinSet(ENABLE_PIN);
  PORTB_PinSet(DIR_PIN);
  delay_ms(state_duration);
  
  // Return to safe state
  uart_print_debug("\r\n[SAFE STATE] EN=LOW, DIR=HIGH\r\n");
  PORTB_PinClear(ENABLE_PIN);
  PORTB_PinSet(DIR_PIN);
  delay_ms(500);
  
  uart_print_debug("\r\nEN/DIR Signal Sequence Test Complete\r\n");
  uart_print_debug("========================================\r\n\r\n");
}