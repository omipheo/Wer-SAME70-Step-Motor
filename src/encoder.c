#include <stdint.h>
#include "encoder.h"
#include "pio_config.h"
#include "timer.h"
#include "pio_config.h"
#include "uart.h"

encoder_state_t encoder = {
    .position = 0,
    .position_degrees = 0,
    .velocity = 0,
    .direction = 0,
    .pulse_count = 0,
    .error_count = 0,
    .a_state = false,
    .b_state = false,
    .z_state = false,
    .enabled = false,
    .last_update_time = 0,
    .line_a_pulses = 0,
    .line_b_pulses = 0,
};

// Simple state-based quadrature decoder
// Treats A and B as a 2-bit binary number (A is MSB, B is LSB)
// States: 00=0, 01=1, 10=2, 11=3
// CW rotation: States increment (0→1→2→3→0)
// CCW rotation: States decrement (0→3→2→1→0)
static uint8_t last_encoded = 0;

void encoder_init(void)
{

  // SAME70 PIO Configuration for encoder inputs
  PIO_PinSetInput(PIOC, ENCODER_A_PIN);
  PIO_PinSetInput(PIOC, ENCODER_B_PIN);
  PIO_PinSetPullUp(PIOC, ENCODER_A_PIN);
  PIO_PinSetPullUp(PIOC, ENCODER_B_PIN);

  // NOTE: Z channel not configured - LPD3806-1024BM-G5-24C is a 2-channel encoder (no Z wire)
  // PORTA_PinSetInput(ENCODER_Z_PIN);
  // PORTA_PinSetPullUp(ENCODER_Z_PIN);

  // Enable interrupts on both edges for A and B
  // SAME70 PIO interrupt configuration:
  // AIMER = Additional Interrupt Mode Enable Register (enables additional interrupt modes)
  // ESR = Edge/Level Selection Register (edge detection)
  // AIMDR = Additional Interrupt Mode Disable Register (both edges mode)
  PIOC->PIO_AIMER = (1UL << ENCODER_A_PIN) | (1UL << ENCODER_B_PIN);  // Enable additional interrupt modes
  PIOC->PIO_ESR = (1UL << ENCODER_A_PIN) | (1UL << ENCODER_B_PIN);    // Edge detection (not level)
  PIOC->PIO_AIMDR = (1UL << ENCODER_A_PIN) | (1UL << ENCODER_B_PIN);  // Both edges (not single edge)

  // Enable interrupts for encoder A and B pins
  PIOC->PIO_IER = (1UL << ENCODER_A_PIN) | (1UL << ENCODER_B_PIN);

  // Enable PIO interrupts in NVIC (PIOA not needed since no Z channel)
  NVIC_SetPriority(PIOC_IRQn, 1);
  NVIC_EnableIRQ(PIOC_IRQn);

  encoder.a_state = PIO_PinGet(PIOC, ENCODER_A_PIN);
  encoder.b_state = PIO_PinGet(PIOC, ENCODER_B_PIN);
  encoder.z_state = false;  // No Z channel on LPD3806-1024BM-G5-24C

  // Initialize last_encoded with current state (A is MSB, B is LSB)
  last_encoded = (encoder.a_state << 1) | encoder.b_state;

  encoder.position = 0;
  encoder.position_degrees = 0;
  encoder.velocity = 0;
  encoder.direction = 0;
  encoder.pulse_count = 0;
  encoder.error_count = 0;
  encoder.enabled = true;
  encoder.last_update_time = millis();
  encoder.line_a_pulses = 0;
  encoder.line_b_pulses = 0;
}

void encoder_update(void)
{
  if (!encoder.enabled)
  {
    return;
  }

  uint32_t current_time = millis();
  if (current_time != encoder.last_update_time)
  {
    encoder.velocity =
        encoder.direction * 1000 / (current_time - encoder.last_update_time);
    encoder.last_update_time = current_time;
  }
}

void encoder_enable(bool enable){
  encoder.enabled = enable;
  if (!enable)
  {
    encoder.velocity = 0;
    encoder.direction = 0;
  }
}

void encoder_reset_position(void){
  encoder.position = 0;
  encoder.position_degrees = 0;
  encoder.pulse_count = 0;
  encoder.velocity = 0;
  encoder.direction = 0;
  encoder.line_a_pulses = 0;
  encoder.line_b_pulses = 0;
}

int32_t encoder_get_position(void) { return encoder.position; }

int32_t encoder_get_position_degrees(void) { return encoder.position_degrees; }

int32_t encoder_get_velocity(void) { return encoder.velocity; }

int32_t encoder_get_direction(void) { return encoder.direction; }

uint32_t encoder_get_pulse_count(void) { return encoder.pulse_count; }

uint32_t encoder_get_error_count(void) { return encoder.error_count; }

bool encoder_is_enabled(void) { return encoder.enabled; }

float encoder_pulses_to_degrees(int32_t pulses)
{
  return (float)pulses * ENCODER_DEGREES_PER_PULSE;
}

int32_t encoder_degrees_to_pulses(float degrees)
{
  return (int32_t)(degrees / ENCODER_DEGREES_PER_PULSE);
}

void encoder_set_position(int32_t position)
{
  encoder.position = position;
  encoder.position_degrees = (position * 360) / ENCODER_PULSES_PER_REVOLUTION;
  if (encoder.position_degrees < 0)
  {
    encoder.position_degrees += 360;
  }
  if (encoder.position_degrees >= 360)
  {
    encoder.position_degrees -= 360;
  }
}

static volatile bool processing_encoder = false;

void encoder_process_transition(bool a_new, bool b_new)
{
  // Check if we're already processing to prevent re-entry
  if (processing_encoder)
  {
    return;
  }
  processing_encoder = true;

  if (!encoder.enabled)
  {
    processing_encoder = false;
    return;
  }

  // Update current states
  encoder.a_state = a_new;
  encoder.b_state = b_new;

  // Encode current state as 2-bit value (A is MSB, B is LSB)
  uint8_t current_encoded = (a_new << 1) | b_new;

  // Quadrature decoding using Gray code properties
  // Gray code sequence - only ONE bit changes at a time:
  // CW:  00 → 01 → 11 → 10 → 00 (states: 0→1→3→2→0)
  // CCW: 00 → 10 → 11 → 01 → 00 (states: 0→2→3→1→0)
  //
  // Direction detection formula: sum = (last_A XOR new_B) - (new_A XOR last_B)
  // CW always produces sum = +1
  // CCW always produces sum = -1
  
  int8_t direction = 0;
  bool valid = false;

  // Check if state actually changed
  if (current_encoded != last_encoded)
  {
    uint8_t last_a = (last_encoded >> 1) & 1;
    uint8_t last_b = last_encoded & 1;
    
    // Calculate Gray code direction
    int8_t sum = (last_a ^ b_new) - (a_new ^ last_b);
    
    if (sum == 1)
    {
      // Clockwise
      direction = ENCODER_DIR_CW;
      encoder.position++;
      encoder.pulse_count++;
      valid = true;
    }
    else if (sum == -1)
    {
      // Counter-clockwise
      direction = ENCODER_DIR_CCW;
      encoder.position--;
      encoder.pulse_count++;
      valid = true;
    }
    else
    {
      // Invalid transition (both bits changed or calculation error)
      encoder.error_count++;
      valid = false;
    }
  }

  if (valid)
  {
    encoder.direction = direction;

    // Update position in degrees
    encoder.position_degrees = (encoder.position * 360) / ENCODER_PULSES_PER_REVOLUTION;
    if (encoder.position_degrees < 0)
    {
      encoder.position_degrees += 360;
    }
    if (encoder.position_degrees >= 360)
    {
      encoder.position_degrees -= 360;
    }
  }

  // Store current state for next transition
  last_encoded = current_encoded;

  processing_encoder = false;
}

void encoder_a_interrupt_handler(void)
{

  bool a_new = PIO_PinGet(PIOC, ENCODER_A_PIN);
  bool b_new = PIO_PinGet(PIOC, ENCODER_B_PIN);

  encoder_process_transition(a_new, b_new);
}

void encoder_b_interrupt_handler(void)
{

  bool a_new = PIO_PinGet(PIOC, ENCODER_A_PIN);
  bool b_new = PIO_PinGet(PIOC, ENCODER_B_PIN);

  encoder_process_transition(a_new, b_new);
}

void irq_handler_pioc(void)
{
  uint32_t status = PIOC->PIO_ISR;

  // Check if encoder A or B triggered interrupt
  if (status & (1UL << ENCODER_A_PIN))
  {
    encoder.line_a_pulses++;
    encoder_a_interrupt_handler();
  }

  if (status & (1UL << ENCODER_B_PIN))
  {
    encoder.line_b_pulses++;
    encoder_b_interrupt_handler();
  }
}

void encoder_test_simulate_rotation(int pulses, bool clockwise){
  for (int i = 0; i < pulses; i++){
    if(clockwise){
      // CW sequence: 00 → 01 → 11 → 10 → 00
      encoder_process_transition(0, 1);  // 00→01
      encoder_process_transition(1, 1);  // 01→11
      encoder_process_transition(1, 0);  // 11→10
      encoder_process_transition(0, 0);  // 10→00
    }
    else{
      // CCW sequence: 00 → 10 → 11 → 01 → 00
      encoder_process_transition(1, 0);  // 00→10
      encoder_process_transition(1, 1);  // 10→11
      encoder_process_transition(0, 1);  // 11→01
      encoder_process_transition(0, 0);  // 01→00
    }
  }
}

void encoder_test_print_state(void){
  uint8_t current_state = (encoder.a_state << 1) | encoder.b_state;
  uart_print_value("State: ", current_state);
  uart_print_debug(" | ");
  uart_print_value("A: ", encoder.a_state);
  uart_print_debug(" | ");
  uart_print_value("B: ", encoder.b_state);
  uart_print_debug(" | ");
  uart_print_value("Dir: ", encoder.direction);
  uart_print_debug(" | ");
  uart_print_value("Pos: ", encoder.position);
  uart_print_debug(" | ");
  uart_print_value("Errors: ", encoder.error_count);
  uart_print_debug("\r\n");
}