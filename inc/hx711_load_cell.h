#ifndef __HX711_LOAD_CELL__
#define __HX711_LOAD_CELL__

#include <stdbool.h>
#include <stdint.h>
#include "timer.h"
#include "pio_config.h"

/* Find some other file for these defines */
#define STEPS_PER_REVOLUTION 25600
#define PIE 3.14159265358979323846
#define DEGREES_PER_STEP (360.0 / STEPS_PER_REVOLUTION)
#define MAX_FREQUENCY_HZ 10.0
#define MIN_FREQUENCY_HZ 0.1
#define MAX_AMPLITUDE_DEGREES 10.0
#define MIN_AMPLITUDE_DEGREES 0.1
#define DEFAULT_AMPLITUDE_DEGREES 2.0
#define TIMER_INTERRUPTS_PER_QUARTER_PERIOD 4000

// SAME70 Xplained Ultra HX711 Pin definitions - using pin numbers within port
// Pin numbers are 0-31 for each PIO port (PIOA, PIOB, etc.)
#define HX711_DOUT_PIN 23 // PA23 (PIOA pin 23)
#define HX711_SCK_PIN 24  // PA24 (PIOA pin 22)

#define HX711_TIMEOUT_US 100000
#define HX711_CONVERSION_TIME_US 100
#define HX711_CLOCK_PULSE_US 10

typedef enum
{
  HX711_GAIN_128 = 1,
  HX711_GAIN_64 = 2,
  HX711_GAIN_32 = 3
} hx711_gain_t;

typedef enum
{
  HX711_RATE_10SPS = 0,
  HX711_RATE_80SPS = 1
} hx711_rate_t;

#define LOAD_CELL_CALIBRATION_FACTOR_DEFAULT 1000.0f
#define LOAD_CELL_OFFSET_DEFAULT 0
#define LOAD_CELL_MAX_WEIGHT_G 5000
#define LOAD_CELL_MIN_WEIGHT_G -5000

typedef struct
{
  int32_t raw_value;
  float weight_grams;
  float weight_kg;
  bool is_ready;
  bool is_stable;
  uint32_t last_update_time;
  uint32_t error_count;
  bool enabled;
} load_cell_data_t;

typedef struct
{
  float calibration_factor;
  int32_t offset;
  float tare_weight;
  bool is_calibrated;
  uint32_t calibration_time;
} load_cell_calibration_t;

typedef struct
{
  uint32_t hx711_dout_pin;
  uint32_t hx711_sck_pin;
  Pio *pio_instance;
} hx711_pio_config;

void load_cell_init(hx711_pio_config *pin_config);
void hx711_init(hx711_pio_config *pin_config);

static inline void hx711_clock_high(hx711_pio_config *pin_config)
{
  PIO_PinSet(pin_config->pio_instance, pin_config->hx711_sck_pin);
}

static inline void hx711_clock_low(hx711_pio_config *pin_config)
{
  PIO_PinClear(pin_config->pio_instance, pin_config->hx711_sck_pin);
}

static inline bool hx711_data_read(hx711_pio_config *pin_config)
{
  return PIO_PinGet(pin_config->pio_instance, pin_config->hx711_dout_pin);
}

void hx711_reset_error_count(void);
uint32_t hx711_get_error_count(void);
void hx711_power_up(hx711_pio_config *pin_config);
void hx711_power_down(hx711_pio_config *pin_config);
bool load_cell_is_calibrated(void);
void load_cell_reset_calibration(void);
void load_cell_set_offset(int32_t offset);
void load_cell_set_calibration_factor(float factor);
void load_cell_calibrate(float known_weight_grams);
void load_cell_tare(void);
bool load_cell_is_stable(void);
bool load_cell_is_ready(void);
int32_t load_cell_get_raw_value(void);
float load_cell_get_weight_kg(void);
float load_cell_get_weight_grams(void);
void load_cell_update(hx711_pio_config *pin_config);
bool hx711_read_average(hx711_pio_config * pin_config, int32_t * result, uint8_t samples);
int32_t hx711_read_raw(hx711_pio_config *pin_config);
bool hx711_is_ready(hx711_pio_config *pin_config);
void hx711_enable(hx711_pio_config *pin_config, bool enable);
void hx711_set_rate(hx711_rate_t rate);
void hx711_set_gain(hx711_gain_t gain);

#endif