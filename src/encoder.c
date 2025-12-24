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

typedef enum
{
  QSTATE_00 = 0,
  QSTATE_01 = 1,
  QSTATE_10 = 2,
  QSTATE_11 = 3
} quadrature_state_t;

typedef struct
{
  quadrature_state_t new_state;
  int32_t direction;
  bool valid;
} quadrature_transition_t;


#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-const-variable"
// Correct quadrature state transition table
// Index: [current_state][a_new][b_new]
// Each entry: {next_state, direction, valid}
// States: 00=0, 01=1, 10=2, 11=3
// CW sequence: 00→01→11→10→00 (each transition = +1)
// CCW sequence: 00→10→11→01→00 (each transition = -1)
static const quadrature_transition_t quadrature_table[4][2][2] = {
    // From state 00 (index 0)
    {
        // [00][a=0,b=0] and [00][a=0,b=1]
        {{QSTATE_00, 0, false},    // 00→00 invalid
         {QSTATE_01, 1, true}},    // 00→01 CW +1
        // [00][a=1,b=0] and [00][a=1,b=1]
        {{QSTATE_10, -1, true},    // 00→10 CCW -1
         {QSTATE_11, 0, false}}    // 00→11 invalid
    },
    // From state 01 (index 1)
    {
        // [01][a=0,b=0] and [01][a=0,b=1]
        {{QSTATE_00, -1, true},    // 01→00 CCW -1
         {QSTATE_01, 0, false}},   // 01→01 invalid
        // [01][a=1,b=0] and [01][a=1,b=1]
        {{QSTATE_11, 0, false},    // 01→10 invalid
         {QSTATE_11, 1, true}}     // 01→11 CW +1
    },
    // From state 10 (index 2)
    {
        // [10][a=0,b=0] and [10][a=0,b=1]
        {{QSTATE_00, 1, true},     // 10→00 CW +1
         {QSTATE_01, 0, false}},   // 10→01 invalid
        // [10][a=1,b=0] and [10][a=1,b=1]
        {{QSTATE_10, 0, false},    // 10→10 invalid
         {QSTATE_11, -1, true}}    // 10→11 CCW -1
    },
    // From state 11 (index 3)
    {
        // [11][a=0,b=0] and [11][a=0,b=1]
        {{QSTATE_00, 0, false},    // 11→00 invalid
         {QSTATE_01, -1, true}},   // 11→01 CCW -1
        // [11][a=1,b=0] and [11][a=1,b=1]
        {{QSTATE_10, 1, true},     // 11→10 CW +1
         {QSTATE_11, 0, false}}    // 11→11 invalid
    }
};
#pragma GCC diagnostic pop

static quadrature_state_t current_quadrature_state = QSTATE_00;

void encoder_init(void)
{

  // SAME70 PIO Configuration for encoder inputs
  // Configure PB16, PB17 as inputs with pull-ups and interrupts
  PORTB_PinSetInput(ENCODER_A_PIN);
  PORTB_PinSetInput(ENCODER_B_PIN);
  PORTB_PinSetPullUp(ENCODER_A_PIN);
  PORTB_PinSetPullUp(ENCODER_B_PIN);

  // Configure PA28 as input with pull-up
  PORTA_PinSetInput(ENCODER_Z_PIN);
  PORTA_PinSetPullUp(ENCODER_Z_PIN);

  // Enable interrupts on both edges for A and B
  // SAME70 PIO interrupt configuration:
  // AIMER = Additional Interrupt Mode Enable Register (enables additional
  // interrupt modes) ESR = Edge/Level Selection Register (edge detection)
  // REHLSR = Rising Edge/High Level Selection Register (both edges)
  PIOB->PIO_AIMER = (1UL << ENCODER_A_PIN) |
                         (1UL << ENCODER_B_PIN); // Enable additional interrupt modes
  PIOB->PIO_ESR = (1UL << ENCODER_A_PIN) |
                       (1UL << ENCODER_B_PIN); // Edge detection (not level)
  PIOB->PIO_REHLSR = (1UL << ENCODER_A_PIN) |
                          (1UL << ENCODER_B_PIN); // Both edges (rising and falling)

  // Enable interrupts for encoder A and B pins
  PIOB->PIO_IER = (1UL << ENCODER_A_PIN) | (1UL << ENCODER_B_PIN);

  // Enable interrupts on rising edge for Z
  PIOA->PIO_AIMER = (1UL << ENCODER_Z_PIN);
  PIOA->PIO_ESR = (1UL << ENCODER_Z_PIN);    // Edge detection
  PIOA->PIO_REHLSR = (1UL << ENCODER_Z_PIN); // Rising edge only
  PIOA->PIO_IER = (1UL << ENCODER_Z_PIN);

  // Enable PIO interrupts in NVIC
  NVIC_SetPriority(PIOA_IRQn, 1);
  NVIC_SetPriority(PIOB_IRQn, 1);
  NVIC_EnableIRQ(PIOA_IRQn);
  NVIC_EnableIRQ(PIOB_IRQn);

  encoder.a_state = PORTB_PinGet(ENCODER_A_PIN);
  encoder.b_state = PORTB_PinGet(ENCODER_B_PIN);
  encoder.z_state = PORTA_PinGet(ENCODER_Z_PIN);

  current_quadrature_state =
      (encoder.a_state ? 2 : 0) | (encoder.b_state ? 1 : 0);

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
#ifdef __XC32

  bool a_new = PORTB_PinGet(ENCODER_A_PIN);
  bool b_new = PORTB_PinGet(ENCODER_B_PIN);
  bool z_new = PORTA_PinGet(ENCODER_Z_PIN);

  if (a_new != encoder.a_state || b_new != encoder.b_state)
  {
    const quadrature_transition_t *transition =
        &quadrature_table[current_quadrature_state][a_new][b_new];

    if (transition->valid)
    {
      if (transition->direction != 0)
      {
        encoder.position += transition->direction;
        encoder.pulse_count++;

        encoder.direction = transition->direction;

        encoder.position_degrees =
            (encoder.position * 360) / ENCODER_PULSES_PER_REVOLUTION;
        if (encoder.position_degrees < 0)
        {
          encoder.position_degrees += 360;
        }
        if (encoder.position_degrees >= 360)
        {
          encoder.position_degrees -= 360;
        }
      }

      current_quadrature_state = transition->new_state;
    }
    else
    {
      encoder.error_count++;
    }

    encoder.a_state = a_new;
    encoder.b_state = b_new;
  }

  if (z_new != encoder.z_state && z_new)
  {
    encoder.position = 0;
    encoder.position_degrees = 0;
  }
  encoder.z_state = z_new;
#endif

  uint32_t current_time = millis();
  if (current_time != encoder.last_update_time)
  {
    encoder.velocity =
        encoder.direction * 1000 / (current_time - encoder.last_update_time);
    encoder.last_update_time = current_time;
  }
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

  // Check if state actually changed
  if (a_new == encoder.a_state && b_new == encoder.b_state)
  {
    processing_encoder = false;
    return;
  }

  const quadrature_transition_t *transition =
      &quadrature_table[current_quadrature_state][a_new][b_new];
  if (transition->valid)
  {
    if (transition->direction != 0)
    {
      encoder.position += transition->direction;
      encoder.pulse_count++;
      encoder.direction = transition->direction;
      encoder.position_degrees =
          (encoder.position * 360) / ENCODER_PULSES_PER_REVOLUTION;
      if (encoder.position_degrees < 0)
      {
        encoder.position_degrees += 360;
      }
      if (encoder.position_degrees >= 360)
      {
        encoder.position_degrees -= 360;
      }
    }
    current_quadrature_state = transition->new_state;
  }
  else
  {
    encoder.error_count++;
  }
  encoder.a_state = a_new;
  encoder.b_state = b_new;

  processing_encoder = false;
}

void encoder_a_interrupt_handler(void)
{

  bool a_new = PORTB_PinGet(ENCODER_A_PIN);
  bool b_new = PORTB_PinGet(ENCODER_B_PIN);

  encoder_process_transition(a_new, b_new);
}

void encoder_b_interrupt_handler(void)
{

  bool a_new = PORTB_PinGet(ENCODER_A_PIN);
  bool b_new = PORTB_PinGet(ENCODER_B_PIN);

  encoder_process_transition(a_new, b_new);
}

void encoder_z_interrupt_handler(void)
{

  bool z_new = PORTA_PinGet(ENCODER_Z_PIN);

  if (z_new)
  {
    encoder.position = 0;
    encoder.position_degrees = 0;
  }
  encoder.z_state = z_new;
}

// SAME70 PIO Interrupt Handlers
void irq_handler_pioa(void)
{
  uint32_t status = PIOA->PIO_ISR;

  // Check if encoder Z pin triggered interrupt
  if (status & (1UL << ENCODER_Z_PIN))
  {
    encoder_z_interrupt_handler();
  }
}

void irq_handler_piob(void)
{
  uint32_t status = PIOB->PIO_ISR;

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
  uart_print_value("Position: ", encoder.position);
  uart_print_value("Position Degrees: ", encoder.position_degrees);
  uart_print_value("Pulse Count: ", encoder.pulse_count);
  uart_print_value("Error Count: ", encoder.error_count);
  uart_print_debug("\r\n");
}