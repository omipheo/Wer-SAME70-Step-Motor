#ifndef __ENCODER_H__
#define __ENCODER_H__

#include <stdbool.h>
#include <stdint.h>

#define ENCODER_PULSES_PER_LINE 1000
#define ENCODER_PULSES_PER_REVOLUTION (ENCODER_PULSES_PER_LINE * 4)
#define ENCODER_DEGREES_PER_PULSE (360.0 / ENCODER_PULSES_PER_REVOLUTION)

// SAME70 Xplained Ultra Encoder Pin definitions - using pin numbers within port
// Pin numbers are 0-31 for each PIO port (PIOA, PIOB, etc.)
#define ENCODER_A_PIN 16 // PB16 (PIOB pin 16)
#define ENCODER_B_PIN 17 // PB17 (PIOB pin 17)
#define ENCODER_Z_PIN 28 // PA28 (PIOA pin 28)

typedef struct
{
  int32_t position;
  int32_t position_degrees;
  int32_t velocity;
  int32_t direction;
  uint32_t pulse_count;
  uint32_t error_count;
  bool a_state;
  bool b_state;
  bool z_state;
  bool enabled;
  uint32_t last_update_time;
  uint32_t line_a_pulses;
  uint32_t line_b_pulses;
} encoder_state_t;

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

#define ENCODER_DIR_CW 1
#define ENCODER_DIR_CCW -1
#define ENCODER_DIR_STOP 0

void encoder_init(void);
void encoder_update(void);
void encoder_enable(bool enable);
void encoder_reset_position(void);

int32_t encoder_get_position(void);
int32_t encoder_get_position_degrees(void);
int32_t encoder_get_velocity(void);
int32_t encoder_get_direction(void);
uint32_t encoder_get_pulse_count(void);
uint32_t encoder_get_error_count(void);
bool encoder_is_enabled(void);

float encoder_pulses_to_degrees(int32_t pulses);
int32_t encoder_degrees_to_pulses(float degrees);
void encoder_set_position(int32_t position);

void encoder_a_interrupt_handler(void);
void encoder_b_interrupt_handler(void);
void encoder_z_interrupt_handler(void);

extern encoder_state_t encoder;
#endif