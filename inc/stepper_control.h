#ifndef __STEPPER_CONTROL_H__
#define __STEPPER_CONTROL_H__

#include <stdbool.h>
#include "same70q21.h"

//#define STEPPER_TEST_FN   1

// SAME70 Xplained Ultra Stepper Motor Pin definitions - using pin numbers
// within port Pin numbers are 0-31 for each PIO port (PIOA, PIOB, etc.)
#define STEP_PIN 6   // PA6 (PIOA pin 6)
#define DIR_PIN 2    // PB1 (PIOB pin 1)
#define ENABLE_PIN 3 // PB13 (PIOB pin 13)

#define M2_STEP_PIN 22    // PD22
#define M2_DIR_PIN 20     // PD20
#define M2_EN_PIN 21      // PD21

typedef struct
{
  float frequency_hz;
  float amplitude_degrees;
  uint32_t phase_angle;
  uint32_t step_count;
  uint32_t total_steps;
  int32_t rotate_angle;
  bool direction;
  bool enabled;
  bool running;
} stepper_control_t;

typedef struct
{
  uint32_t step_pin;
  uint32_t dir_pin;
  uint32_t en_pin;
  Pio *port_instance;
  uint32_t timer_instance;
  int32_t phase_increment_fixed;
  int32_t amplitude_fixed;
  int32_t degrees_per_step_fixed;
  int32_t full_period_limit_fixed;
  int32_t actual_position_fixed;
  int32_t step;
  stepper_control_t step_control;
} stepper_config;

typedef struct
{
  uint32_t timestamp;
  int32_t stepper_position;
  int32_t stepper_velocity;
  int32_t stepper_direction;
  uint32_t stepper_frequency;
  uint32_t stepper_amplitude;
  bool stepper_enabled;
  bool stepper_running;
  int32_t encoder_position;
  int32_t encoder_velocity;
  int32_t encoder_direction;
  uint32_t encoder_pulse_count;
  uint32_t encoder_error_count;
  bool encoder_enabled;
  int32_t load_cell_raw_value;
  float load_cell_weight_grams;
  float load_cell_weight_kg;
  bool load_cell_ready;
  bool load_cell_stable;
  bool load_cell_calibrated;
  uint32_t load_cell_error_count;
  bool load_cell_enabled;
  uint16_t checksum;
} motor_status_t;

#define DATA_ID_MOTOR_STEP_COUNT 0xFFFE
#define DATA_ID_MOTOR_ROTATE_ANGLE 0xFFFD
#define DATA_ID_ENCODER_POSITION 0xFFFC
#define DATA_ID_ENCODER_POS_DEGREES 0xFFFB
#define DATA_ID_MOTOR_DIRECTION 0xFFFA
#define DATA_ID_LOADCELL_RAW 0xFFF9
#define DATA_ID_LOADCELL_WEIGHT 0xFFF8
#define DATA_ID_TIMESTAMP 0xFFF7
#define DATA_ID_SYSTEM_STATUS 0xFFF6

#define CMD_HEADER_1 0xAA
#define CMD_HEADER_2 0x55
#define CMD_SET_FREQUENCY 0x01
#define CMD_SET_AMPLITUDE 0x02
#define CMD_SET_DIRECTION 0x03
#define CMD_START_MOTOR 0x04
#define CMD_STOP_MOTOR 0x05

#define CMD_MAX_DATA_SIZE 8
#define CMD_PACKET_SIZE (4 + CMD_MAX_DATA_SIZE + 1)
#define CMD_TIMEOUT_MS 100

#define PACKET_HEADER 0xAA
#define PACKET_FOOTER 0x55
#define PACKET_MAX_SIZE 64

void stepper_init(stepper_config *stepper);
void stepper_update(stepper_config *stepper);
void stepper_set_frequency(stepper_config *stepper, float freq_hz);
void stepper_set_amplitude(stepper_config *stepper, float amplitude_degrees);
void stepper_start(stepper_config *stepper);
bool stepper_stop(stepper_config *stepper);
void stepper_set_direction(stepper_config *stepper, bool direction);
void stepper_enable(stepper_config *stepper);
void stepper_reset_position(stepper_config *stepper);

// Test functions for EN and DIR signals
void stepper_test_en_dir_signals(void);
void stepper_test_en_toggle(uint32_t duration_ms, uint32_t interval_ms);
void stepper_test_dir_toggle(uint32_t duration_ms, uint32_t interval_ms);
void stepper_test_en_dir_sequence(void);

extern stepper_control_t stepper;
extern motor_status_t motor_status;

#endif