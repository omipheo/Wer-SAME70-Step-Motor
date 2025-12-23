#include <instance/pioa.h>
#include <instance/piob.h>
#include <stdint.h>
#include "hx711_load_cell.h"
#include "stepper_control.h"
#include "cordic.h"
#include "timer.h"
#include "pio_config.h"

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

  if (stepper.phase_angle >= (uint32_t)full_period_limit_fixed)
  {
    int32_t step_count_delta = 0 - step;
    int32_t abs_step_count_delta =
        (step_count_delta >= 0) ? step_count_delta : -step_count_delta;
    if (abs_step_count_delta > 0)
    {
      while (abs_step_count_delta)
      {
        PORTB_PinSet(DIR_PIN);
        delay_us(10);
        PORTA_PinSet(STEP_PIN);
        delay_us(10);
        PORTA_PinClear(STEP_PIN);
        delay_us(10);
        stepper.step_count++;
        abs_step_count_delta--;
      }
    }
    else
    {
      while (abs_step_count_delta)
      {
        PORTB_PinClear(DIR_PIN);
        delay_us(10);
        PORTA_PinSet(STEP_PIN);
        delay_us(10);
        PORTA_PinClear(STEP_PIN);
        delay_us(10);
        stepper.step_count++;
        abs_step_count_delta--;
      }
    }
    stepper.phase_angle = 0;
    stepper.step_count = 0;
    stepper.rotate_angle = 0;
    last_sine_value = 0;
    step = 0;
    return;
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
    last_sine_value = 0;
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
  last_sine_value = 0;
  step = 0;
}