#include "hx711_load_cell.h"

static load_cell_data_t load_cell_data = {
    .raw_value = 0,
    .weight_grams = 0.0f,
    .weight_kg = 0.0f,
    .is_ready = false,
    .is_stable = false,
    .last_update_time = 0,
    .error_count = 0,
    .enabled = false};

static load_cell_calibration_t load_cell_calibration = {
    .calibration_factor = LOAD_CELL_CALIBRATION_FACTOR_DEFAULT,
    .offset = LOAD_CELL_OFFSET_DEFAULT,
    .tare_weight = 0.0f,
    .is_calibrated = false,
    .calibration_time = 0};

static hx711_gain_t current_gain = HX711_GAIN_128;
static hx711_rate_t current_rate = HX711_RATE_10SPS;

void hx711_init(hx711_pio_config *pin_config)
{

  // Configure GPIO pins for HX711 on SAME70
  // PA22 (SCK) as output, PA23 (DOUT) as input
  PIO_PinSetOutput(pin_config->pio_instance, pin_config->hx711_sck_pin); // PA22 as output
  PIO_PinSetInput(pin_config->pio_instance, pin_config->hx711_dout_pin);  // PA23 as input
  PIO_PinClear(pin_config->pio_instance, pin_config->hx711_sck_pin);      // Start with SCK low

  // PIO configuration is handled by PIO_PinSetInput/Output macros
  // No additional PIO register configuration needed
  load_cell_calibration.calibration_factor = LOAD_CELL_CALIBRATION_FACTOR_DEFAULT;
  load_cell_calibration.offset = LOAD_CELL_OFFSET_DEFAULT;
  load_cell_calibration.tare_weight = 0.0f;
  load_cell_calibration.is_calibrated = false;

  hx711_power_up(pin_config);

  delay_ms(100);
}

void hx711_set_gain(hx711_gain_t gain) { current_gain = gain; }

void hx711_set_rate(hx711_rate_t rate) { current_rate = rate; }

void hx711_enable(hx711_pio_config *pin_config, bool enable)
{
  load_cell_data.enabled = enable;
  if (!enable)
  {
    hx711_power_down(pin_config);
  }
  else
  {
    hx711_power_up(pin_config);
  }
}

bool hx711_is_ready(hx711_pio_config *pin_config) { return !hx711_data_read(pin_config); }

int32_t hx711_read_raw(hx711_pio_config *pin_config)
{
  if (!load_cell_data.enabled)
  {
    return 0;
  }

  uint32_t timeout_start = millis();

  while (hx711_data_read(pin_config))
  {
    if ((millis() - timeout_start) > HX711_TIMEOUT_US / 1000)
    {
      load_cell_data.error_count++;
      return 0;
    }
  }

  int32_t value = 0;

  for (int i = 0; i < 24; i++)
  {
    hx711_clock_high(pin_config);
    delay_us(HX711_CLOCK_PULSE_US);

    value = (value << 1) | (hx711_data_read(pin_config) ? 1 : 0);

    hx711_clock_low(pin_config);
    delay_us(HX711_CLOCK_PULSE_US);
  }

  for (int i = 0; i < current_gain; i++)
  {
    hx711_clock_high(pin_config);
    delay_us(HX711_CLOCK_PULSE_US);
    hx711_clock_low(pin_config);
    delay_us(HX711_CLOCK_PULSE_US);
  }

  if (value & 0x800000)
  {
    value |= 0xFF000000;
  }

  return value;
}

bool hx711_read_average(hx711_pio_config * pin_config, int32_t * result, uint8_t samples)
{
  if (!result || samples == 0)
  {
    return false;
  }

  int64_t sum = 0;
  uint8_t valid_samples = 0;

  for (uint8_t i = 0; i < samples; i++)
  {
    int32_t reading = hx711_read_raw(pin_config);
    if (reading != 0)
    {
      sum += reading;
      valid_samples++;
    }
    delay_ms(1);
  }

  if (valid_samples > 0)
  {
    *result = (int32_t)(sum / valid_samples);
    return true;
  }

  return false;
}

void load_cell_init(hx711_pio_config *pin_config)
{
  hx711_init(pin_config);

  load_cell_data.raw_value = 0;
  load_cell_data.weight_grams = 0.0f;
  load_cell_data.weight_kg = 0.0f;
  load_cell_data.is_ready = false;
  load_cell_data.is_stable = false;
  load_cell_data.last_update_time = millis();
  load_cell_data.error_count = 0;
  load_cell_data.enabled = true;

  load_cell_data.last_update_time = millis();

  hx711_set_gain(HX711_GAIN_128);
  hx711_set_rate(HX711_RATE_10SPS);
}

void load_cell_update(hx711_pio_config *pin_config)
{
  if (!load_cell_data.enabled)
  {
    return;
  }

  int32_t raw_value = hx711_read_raw(pin_config);

  if (raw_value != 0)
  {
    load_cell_data.raw_value = raw_value;

    if (load_cell_calibration.is_calibrated)
    {
      float weight_raw = (float)(raw_value - load_cell_calibration.offset);
      load_cell_data.weight_grams =
          weight_raw / load_cell_calibration.calibration_factor;
      load_cell_data.weight_kg = load_cell_data.weight_grams / 1000.0f;

      load_cell_data.weight_grams -= load_cell_calibration.tare_weight;
      load_cell_data.weight_kg -= (load_cell_calibration.tare_weight / 1000.0f);

      if (load_cell_data.weight_grams > LOAD_CELL_MAX_WEIGHT_G)
      {
        load_cell_data.weight_grams = LOAD_CELL_MAX_WEIGHT_G;
      }
      else if (load_cell_data.weight_grams < LOAD_CELL_MIN_WEIGHT_G)
      {
        load_cell_data.weight_grams = LOAD_CELL_MIN_WEIGHT_G;
      }
    }
    else
    {
      load_cell_data.weight_grams = 0.0f;
      load_cell_data.weight_kg = 0.0f;
    }

    load_cell_data.is_ready = true;
    load_cell_data.last_update_time = millis();

    static float last_weight = 0.0f;
    static uint32_t last_stable_time = 0;

    if (millis() - last_stable_time > 100)
    {
      float weight_diff = load_cell_data.weight_grams - last_weight;
      if (weight_diff < 0.0f)
        weight_diff = -weight_diff;
      if (weight_diff < 0.1f)
      {
        load_cell_data.is_stable = true;
      }
      else
      {
        load_cell_data.is_stable = false;
      }
      last_weight = load_cell_data.weight_grams;
      last_stable_time = millis();
    }
  }
  else
  {
    load_cell_data.is_ready = false;
    load_cell_data.is_stable = false;
  }
}

float load_cell_get_weight_grams(void) { return load_cell_data.weight_grams; }

float load_cell_get_weight_kg(void) { return load_cell_data.weight_kg; }

int32_t load_cell_get_raw_value(void) { return load_cell_data.raw_value; }

bool load_cell_is_ready(void) { return load_cell_data.is_ready; }

bool load_cell_is_stable(void)
{
  return load_cell_data.is_stable;
}

void load_cell_tare(void)
{
  if (load_cell_data.is_ready)
  {
    load_cell_calibration.tare_weight = load_cell_data.weight_grams;
  }
}

void load_cell_calibrate(float known_weight_grams)
{
  if (known_weight_grams <= 0.0f || !load_cell_data.is_ready)
  {
    return;
  }

  float raw_difference =
      (float)(load_cell_data.raw_value - load_cell_calibration.offset);
  load_cell_calibration.calibration_factor =
      raw_difference / known_weight_grams;

  load_cell_calibration.is_calibrated = true;
  load_cell_calibration.calibration_time = millis();
}

void load_cell_set_calibration_factor(float factor)
{
  if (factor > 0.0f)
  {
    load_cell_calibration.calibration_factor = factor;
    load_cell_calibration.is_calibrated = true;
  }
}

void load_cell_set_offset(int32_t offset)
{
  load_cell_calibration.offset = offset;
}

void load_cell_reset_calibration(void)
{
  load_cell_calibration.calibration_factor =
      LOAD_CELL_CALIBRATION_FACTOR_DEFAULT;
  load_cell_calibration.offset = LOAD_CELL_OFFSET_DEFAULT;
  load_cell_calibration.tare_weight = 0.0f;
  load_cell_calibration.is_calibrated = false;
  load_cell_calibration.calibration_time = 0;
}

bool load_cell_is_calibrated(void)
{
  return load_cell_calibration.is_calibrated;
}

void hx711_power_down(hx711_pio_config *pin_config)
{
  hx711_clock_high(pin_config);
  delay_us(HX711_CLOCK_PULSE_US);
  hx711_clock_low(pin_config);
  delay_us(HX711_CLOCK_PULSE_US);
}

void hx711_power_up(hx711_pio_config *pin_config)
{
  hx711_clock_low(pin_config);
  delay_ms(100);
}

uint32_t hx711_get_error_count(void) { return load_cell_data.error_count; }

void hx711_reset_error_count(void) { load_cell_data.error_count = 0; }