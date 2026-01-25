#include "uart.h"

/* Require stepper motor implementation */
motor_status_t motor_status = {
    .timestamp = 0,
    .stepper_position = 0,
    .stepper_velocity = 0,
    .stepper_direction = 0,
    .stepper_frequency = 0,
    .stepper_amplitude = 0,
    .stepper_enabled = false,
    .stepper_running = false,
    .encoder_position = 0,
    .encoder_velocity = 0,
    .encoder_direction = 0,
    .encoder_pulse_count = 0,
    .encoder_error_count = 0,
    .encoder_enabled = false,
    .load_cell_raw_value = 0,
    .load_cell_weight_grams = 0.0f,
    .load_cell_weight_kg = 0.0f,
    .load_cell_ready = false,
    .load_cell_stable = false,
    .load_cell_calibrated = false,
    .load_cell_error_count = 0,
    .load_cell_enabled = false,
    .checksum = 0
};


static uint32_t last_binary_tx_time = 0;

/*  DMA Functionality is not implemented */
static volatile bool dma_transfer_complete = true;
static volatile bool dma_transfer_error = false;
static uint8_t dma_tx_buffer[PACKET_MAX_SIZE + 8];


void uart_init(uint32_t baudrate){
  PIOB->PIO_ABCDSR[0] |= (1 << 4);
  PIOB->PIO_ABCDSR[1] |= (1 << 4);
  PIOB->PIO_PDR |= (1 << 4);

  PIOA->PIO_ABCDSR[0] &= ~(1 << 21);
  PIOA->PIO_ABCDSR[1] &= ~(1 << 21);
  PIOA->PIO_PDR |= (1 << 21);

  PMC->PMC_PCER0 = PMC_PCER0_PID14;

  USART1->US_CR = US_CR_RXEN | US_CR_TXEN;
  USART1->US_MR = US_MR_USART_MODE_NORMAL | US_MR_CHRL_8_BIT | US_MR_PAR_NO |
                  US_MR_NBSTOP_1_BIT;
  USART1->US_BRGR = US_BRGR_CD(F_CPU / 16 / baudrate);

  /*  Enable the RX interrupt */
  USART1->US_IER |= US_IER_RXRDY;
  NVIC_SetPriority(USART1_IRQn, 1);
  NVIC_EnableIRQ(USART1_IRQn);
}

void uart_send_byte(char c)
{
  while (0 == (USART1->US_CSR & US_CSR_TXEMPTY))
    ;
  USART1->US_THR = c;
}

void uart_send_string(const char *s)
{
  while (*s)
    uart_send_byte(*s++);
}

void uart_send_packet(const uint8_t *data, uint16_t length)
{
  uart_send_byte(PACKET_HEADER);

  uart_send_byte((uint8_t)(length & 0xFF));
  uart_send_byte((uint8_t)((length >> 8) & 0xFF));

  for (uint16_t i = 0; i < length; i++)
  {
    uart_send_byte(data[i]);
  }

  uint16_t checksum = uart_calculate_checksum(data, length);
  uart_send_byte((uint8_t)(checksum & 0xFF));
  uart_send_byte((uint8_t)((checksum >> 8) & 0xFF));

  uart_send_byte(PACKET_FOOTER);
}

bool uart_receive_byte(uint8_t *data)
{ 
  // Check if data is available
  if (USART1->US_CSR & US_CSR_RXRDY)
  {
    // Check for errors
    if (USART1->US_CSR & (US_CSR_OVRE | US_CSR_FRAME | US_CSR_PARE_Msk))
    {
      // Reset receiver on error
      USART1->US_CR = US_CR_RSTSTA;
      return false;
    }

    // Read received byte
    *data = (uint8_t)USART1->US_RHR;
    return true;
  }
  return false;
}

bool uart_receiver_is_ready(void)
{
  return (USART1->US_CSR & UART_SR_RXRDY) != 0;
}


bool uart_receive_packet(uint8_t *buffer, uint16_t *length)
{
  static uint8_t rx_buffer[PACKET_MAX_SIZE];
  static uint16_t rx_index = 0;
  static bool receiving = false;
  static uint16_t expected_length = 0;
  static uint16_t received_length = 0;
  static uint16_t received_checksum = 0;

  uint8_t byte;

  while (uart_receive_byte(&byte))
  {
    if (!receiving)
    {
      if (byte == PACKET_HEADER)
      {
        receiving = true;
        rx_index = 0;
        received_length = 0;
        received_checksum = 0;
      }
    }
    else
    {
      if (rx_index == 0)
      {
        expected_length = byte;
      }
      else if (rx_index == 1)
      {
        expected_length |= (byte << 8);
      }
      else if (rx_index < expected_length + 2)
      {
        rx_buffer[rx_index - 2] = byte;
        received_length++;
      }
      else if (rx_index == expected_length + 2)
      {
        received_checksum = byte;
      }
      else if (rx_index == expected_length + 3)
      {
        received_checksum |= (byte << 8);

        if (uart_verify_checksum(rx_buffer, expected_length,
                                 received_checksum))
        {
          for (uint16_t i = 0; i < expected_length; i++)
          {
            buffer[i] = rx_buffer[i];
          }
          *length = expected_length;
          receiving = false;
          return true;
        }
        else
        {
          receiving = false;
        }
      }
      else if (byte == PACKET_FOOTER)
      {
        receiving = false;
      }

      rx_index++;
    }
  }

  return false;
}

/***** USART1 IRQ Handler for procesing received data ******/
void irq_handler_usart1(void){
  uint32_t status = USART1->US_CSR;

  /*  Handle received data  */
  if(status & US_CSR_RXRDY){
    uint8_t received_byte = (uint8_t)USART1->US_RHR;
    uart_process_command_byte(received_byte);
  }

  /*  Handle errors */
  if (status & (US_CSR_OVRE | US_CSR_FRAME | US_CSR_PARE_Msk)){
    /*  Reset error status  */
    USART1->US_CR = US_CR_RSTSTA;
  }
}

void uart_send_stepper_status(void)
{
  uart_send_string("STEPPER: ");
  uart_print_value("Pos", stepper.step_count);
  uart_print_value("Vel", stepper.frequency_hz);
  uart_print_value("Dir", stepper.direction ? 1 : -1);
  uart_print_value("Freq", stepper.frequency_hz);
  uart_print_value("Amp", stepper.amplitude_degrees);
  uart_send_string(stepper.enabled ? "ENABLED" : "DISABLED");
  uart_send_string("\r\n");
}

uint16_t uart_calculate_checksum(const uint8_t *data, uint16_t length)
{
  uint16_t checksum = 0;
  for (uint16_t i = 0; i < length; i++)
  {
    checksum += data[i];
  }
  return checksum;
}

bool uart_verify_checksum(const uint8_t *data, uint16_t length,
                          uint16_t checksum)
{
  return (uart_calculate_checksum(data, length) == checksum);
}

void uart_print_debug(const char *message)
{
  uart_send_string("[DEBUG] ");
  uart_send_string(message);
  uart_send_string("\r\n");
}

void uart_print_debug_number(uint32_t number)
{
  // Convert unsigned 32-bit number to string and send via UART
  // Handle special case of 0
  if (number == 0)
  {
    uart_send_byte('0');
    return;
  }

  // Buffer to store digits in reverse order
  char buffer[10];  // 32-bit max is 4,294,967,295 (10 digits)
  int32_t index = 0;

  // Extract digits from right to left
  while (number > 0 && index < 10)
  {
    buffer[index] = '0' + (number % 10);
    number /= 10;
    index++;
  }

  // Send digits in correct order (reverse of extraction)
  for (int32_t i = index - 1; i >= 0; i--)
  {
    uart_send_byte(buffer[i]);
  }
}

void uart_print_value(const char *name, int32_t value)
{
  uart_send_string(name);
  uart_send_string("=");

  char buffer[12];
  int32_t temp = value;
  int8_t i = 0;

  if (temp < 0)
  {
    uart_send_byte('-');
    temp = -temp;
  }

  if (temp == 0)
  {
    uart_send_byte('0');
  }
  else
  {
    while (temp > 0)
    {
      buffer[i++] = '0' + (temp % 10);
      temp /= 10;
    }

    while (i > 0)
    {
      uart_send_byte(buffer[--i]);
    }
  }

  uart_send_string(" ");
}

void uart_print_float(const char *name, float value)
{
  uart_send_string(name);
  uart_send_string("=");

  int32_t integer_part = (int32_t)value;
  int32_t decimal_part = (int32_t)((value - integer_part) * 1000);

  uart_print_value("", integer_part);
  uart_send_byte('.');
  uart_print_value("", decimal_part);
  uart_send_string(" ");
}

void uart_send_data_with_id(uint16_t data_id, const void *data,
                            uint8_t data_size)
{
  uart_send_byte((uint8_t)(data_id >> 8));
  uart_send_byte((uint8_t)(data_id & 0xFF));

  const uint8_t *data_bytes = (const uint8_t *)data;
  for (uint8_t i = 0; i < data_size; i++)
  {
    uart_send_byte(data_bytes[i]);
  }
}

void uart_send_16bit_data(uint16_t data_id, int16_t value)
{
  uint8_t bytes[2];
  bytes[0] = (uint8_t)(value >> 8);
  bytes[1] = (uint8_t)(value & 0xFF);
  uart_send_data_with_id(data_id, bytes, sizeof(int16_t));
}

void uart_send_32bit_data(uint16_t data_id, int32_t value)
{
  uint8_t bytes[4];
  bytes[0] = (uint8_t)(value >> 24);
  bytes[1] = (uint8_t)(value >> 16);
  bytes[2] = (uint8_t)(value >> 8);
  bytes[3] = (uint8_t)(value & 0xFF);
  uart_send_data_with_id(data_id, bytes, sizeof(int32_t));
}

void uart_send_float_data(uint16_t data_id, float value)
{
  uint8_t bytes[4];
  uint32_t float_bits = *(uint32_t *)&value;

  bytes[0] = (uint8_t)(float_bits >> 24);
  bytes[1] = (uint8_t)(float_bits >> 16);
  bytes[2] = (uint8_t)(float_bits >> 8);
  bytes[3] = (uint8_t)(float_bits & 0xFF);

  uart_send_data_with_id(data_id, bytes, sizeof(float));
}

void uart_dma_send_packet(const uint8_t *data, uint16_t length)
{

  while (!dma_transfer_complete)
    ;

  uint16_t packet_index = 0;

  dma_tx_buffer[packet_index++] = PACKET_HEADER;

  dma_tx_buffer[packet_index++] = (uint8_t)(length & 0xFF);
  dma_tx_buffer[packet_index++] = (uint8_t)((length >> 8) & 0xFF);

  for (uint16_t i = 0; i < length; i++)
  {
    dma_tx_buffer[packet_index++] = data[i];
  }

  uint16_t checksum = uart_calculate_checksum(data, length);
  dma_tx_buffer[packet_index++] = (uint8_t)(checksum & 0xFF);
  dma_tx_buffer[packet_index++] = (uint8_t)((checksum >> 8) & 0xFF);

  dma_tx_buffer[packet_index++] = PACKET_FOOTER;

  dma_transfer_complete = true;

}

bool uart_dma_is_busy(void) { return !dma_transfer_complete; }

void uart_dma_wait_complete(void)
{
  while (!dma_transfer_complete)
    ;
}

void uart_send_encoder_status(void)
{
  uart_send_string("ENCODER: ");
  uart_print_value("Pos", encoder_get_position());
  uart_print_value("Vel", encoder_get_velocity());
  uart_print_value("Dir", encoder_get_direction());
  uart_print_value("Pulses", encoder_get_pulse_count());
  uart_print_value("Errors", encoder_get_error_count());
  uart_send_string(encoder_is_enabled() ? "ENABLED" : "DISABLED");
  uart_send_string("\r\n");
}

void uart_send_motor_status(void)
{
  motor_status.timestamp = millis();
  motor_status.stepper_position = stepper.step_count;
  motor_status.stepper_velocity = stepper.frequency_hz;
  motor_status.stepper_direction = stepper.direction ? 1 : -1;
  motor_status.stepper_frequency = stepper.frequency_hz;
  motor_status.stepper_amplitude = stepper.amplitude_degrees;
  motor_status.stepper_enabled = stepper.enabled;
  motor_status.stepper_running = stepper.running;
  motor_status.encoder_position = encoder_get_position();
  motor_status.encoder_velocity = encoder_get_velocity();
  motor_status.encoder_direction = encoder_get_direction();
  motor_status.encoder_pulse_count = encoder_get_pulse_count();
  motor_status.encoder_error_count = encoder_get_error_count();
  motor_status.encoder_enabled = encoder_is_enabled();

  motor_status.load_cell_raw_value = load_cell_get_raw_value();
  motor_status.load_cell_weight_grams = load_cell_get_weight_grams();
  motor_status.load_cell_weight_kg = load_cell_get_weight_kg();
  motor_status.load_cell_ready = load_cell_is_ready();
  motor_status.load_cell_stable = load_cell_is_stable();
  motor_status.load_cell_calibrated = load_cell_is_calibrated();
  motor_status.load_cell_error_count = hx711_get_error_count();
  motor_status.load_cell_enabled = true;

  uart_dma_send_packet((uint8_t *)&motor_status, sizeof(motor_status_t));
}

void uart_send_load_cell_status(void)
{
  uart_send_string("LOAD_CELL: ");
  uart_print_value("Raw", load_cell_get_raw_value());
  uart_print_float("Weight_g", load_cell_get_weight_grams());
  uart_print_float("Weight_kg", load_cell_get_weight_kg());
  uart_send_string(load_cell_is_ready() ? "READY" : "NOT_READY");
  uart_send_string(load_cell_is_stable() ? " STABLE" : " UNSTABLE");
  uart_send_string(load_cell_is_calibrated() ? " CALIBRATED" : " UNCALIBRATED");
  uart_print_value(" Errors", hx711_get_error_count());
  uart_send_string("\r\n");
}

void uart_send_binary_data(stepper_config *stepper)
{
  uint32_t current_time = millis();

  if (current_time - last_binary_tx_time < BINARY_TX_PERIOD_MS)
  {
    return;
  }

  last_binary_tx_time = current_time;

  uart_send_32bit_data(DATA_ID_TIMESTAMP, last_binary_tx_time);

  int32_t step_count_normal = stepper->step_control.step_count;
  uart_send_32bit_data(DATA_ID_MOTOR_STEP_COUNT, step_count_normal);

  int32_t rotate_angle_normal = stepper->step_control.rotate_angle >> FIXED_POINT_SHIFT;
  uart_send_32bit_data(DATA_ID_MOTOR_ROTATE_ANGLE, rotate_angle_normal);

  int32_t encoder_pos = encoder_get_position();
  uart_send_32bit_data(DATA_ID_ENCODER_POSITION, encoder_pos);

  int32_t encoder_pos_degrees = encoder_get_position_degrees();
  uart_send_32bit_data(DATA_ID_ENCODER_POS_DEGREES, encoder_pos_degrees);

  int16_t direction = stepper->step_control.direction ? 1 : -1;
  uart_send_16bit_data(DATA_ID_MOTOR_DIRECTION, direction);

  int32_t loadcell_raw = load_cell_get_raw_value();
  uart_send_32bit_data(DATA_ID_LOADCELL_RAW, loadcell_raw);

  float loadcell_weight = load_cell_get_weight_grams();
  uart_send_float_data(DATA_ID_LOADCELL_WEIGHT, loadcell_weight);

  uint16_t system_status = 0;
  if (stepper->step_control.enabled)
    system_status |= 0x01;
  if (stepper->step_control.running)
    system_status |= 0x02;
  if (encoder_is_enabled())
    system_status |= 0x04;
  if (load_cell_is_ready())
    system_status |= 0x08;
  if (load_cell_is_stable())
    system_status |= 0x10;
  if (load_cell_is_calibrated())
    system_status |= 0x20;

  uart_send_16bit_data(DATA_ID_SYSTEM_STATUS, (int16_t)system_status);
}

void uart_send_test_binary_data(void)
{
  static uint32_t test_counter = 0;

  uart_send_32bit_data(DATA_ID_TIMESTAMP, (int32_t)test_counter);
  uart_send_32bit_data(DATA_ID_MOTOR_STEP_COUNT, (int32_t)12345);
  uart_send_32bit_data(DATA_ID_MOTOR_ROTATE_ANGLE, (int32_t)90);
  uart_send_32bit_data(DATA_ID_ENCODER_POSITION, (int32_t)54321);
  uart_send_32bit_data(DATA_ID_ENCODER_POS_DEGREES, (int32_t)180);
  uart_send_16bit_data(DATA_ID_MOTOR_DIRECTION, (int16_t)1);
  uart_send_32bit_data(DATA_ID_LOADCELL_RAW, (int32_t)1000000);
  uart_send_float_data(DATA_ID_LOADCELL_WEIGHT, 25.5f);
  uart_send_16bit_data(DATA_ID_SYSTEM_STATUS, (int16_t)0x2F);

  test_counter++;
}

void uart_process_command(uint8_t command_id, const uint8_t *data,
                          uint8_t data_length)
{
  extern stepper_config stepper1;
  switch (command_id)
  {
  case CMD_SET_FREQUENCY:
    if (data_length == 2)
    {
      uint16_t freq_fixed = (data[0] << 8) | data[1];
      float frequency = freq_fixed / 100.0f;
      stepper_stop(&stepper1);
      stepper_set_frequency(&stepper1, frequency);
      stepper_start(&stepper1);
      uart_send_ack(command_id, true);
    }
    else
    {
      uart_send_ack(command_id, false);
    }
    break;

  case CMD_SET_AMPLITUDE:
    if (data_length == 2)
    {
      uint16_t amp_fixed = (data[0] << 8) | data[1];
      float amplitude = amp_fixed / 100.0f;
      stepper_stop(&stepper1);
      stepper_set_amplitude(&stepper1, amplitude);
      stepper_start(&stepper1);
      uart_send_ack(command_id, true);
    }
    else
    {
      uart_send_ack(command_id, false);
    }
    break;

  case CMD_SET_DIRECTION:
    if (data_length == 1)
    {
      bool direction = (data[0] != 0);
      stepper_stop(&stepper1);
      stepper_set_direction(&stepper1, direction);
      stepper_start(&stepper1);
      uart_send_ack(command_id, true);
    }
    else
    {
      uart_send_ack(command_id, false);
    }
    break;

  case CMD_START_MOTOR:
    stepper_start(&stepper1);
    uart_send_ack(command_id, true);
    break;

  case CMD_STOP_MOTOR:
    stepper_stop(&stepper1);
    uart_send_ack(command_id, true);
    break;

  default:
    uart_send_ack(command_id, false);
    break;
  }
}

void uart_process_command_byte(uint8_t byte)
{
  static uint8_t rx_buffer[CMD_PACKET_SIZE];
  static uint8_t rx_index = 0;
  static bool header_received = false;
  static uint8_t expected_length = 0;
  static uint32_t current_time1 = 0;
  static uint32_t last_time = 0;

  rx_buffer[rx_index] = byte;

  current_time1 = millis();
  if (current_time1 - last_time > 50 && rx_index > 0)
  {
    rx_index = 0;
    header_received = false;
    expected_length = 0;
    last_time = current_time1;
  }
  last_time = current_time1;

  switch (rx_index)
  {
  case 0:
    if (byte == CMD_HEADER_1)
    {
      rx_index++;
      header_received = true;
    }
    else
    {
      rx_index = 0;
      header_received = false;
      expected_length = 0;
    }
    break;
  case 1:
    if (byte == CMD_HEADER_2)
    {
      rx_index++;
      header_received = true;
    }
    else
    {
      rx_index = 0;
      header_received = false;
      expected_length = 0;
    }
    break;
  case 2:
    rx_index++;
    break;
  case 3:
    rx_index++;
    expected_length =
        4 + rx_buffer[3] +
        1; // Fixed: use rx_buffer[3] (LEN), not rx_buffer[2] (CMD_ID)
    if (expected_length > CMD_PACKET_SIZE)
    {
      rx_index = 0;
      header_received = false;
      expected_length = 0;
    }
    break;
  default:
    if (header_received == true)
    {
      rx_index++;
      if (rx_index == expected_length)
      { // Fixed: removed + 1 (rx_index equals
        // expected_length after last byte)
        uart_process_command(rx_buffer[2], &rx_buffer[4], rx_buffer[3]);
        rx_index = 0;
        header_received = false;
        expected_length = 0;
      }
    }
    else
    {
      rx_index = 0;
      header_received = false;
      expected_length = 0;
    }
    break;
  }
}
void uart_send_ack(uint8_t command_id, bool success)
{
  uint8_t ack_packet[4];
  ack_packet[0] = CMD_HEADER_1;
  ack_packet[1] = CMD_HEADER_2;
  ack_packet[2] = command_id | 0x80;
  ack_packet[3] = success ? 0x01 : 0x00;

  uart_send_packet(ack_packet, 4);
}
