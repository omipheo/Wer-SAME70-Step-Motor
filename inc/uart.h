#ifndef __UART_H__
#define __UART_H__

#include <stdbool.h>
#include <stdint.h>
#include "same70q21.h"
#include "stepper_control.h"
#include "encoder.h"
#include "cordic.h"
#include "hx711_load_cell.h"

#define UART_DMA_CHANNEL 0
#define UART_DMA_TRIGGER_SRC 0x1A
#define UART_DMA_PRIORITY 2
#define UART_DMA_BURST_LENGTH 1
#define UART_DMA_TRANSFER_SIZE DMAC_BTCTRL_BEATSIZE_BYTE_Val

#define BINARY_TX_PERIOD_MS 50

/***** UART basic functions ******/
void uart_init(uint32_t baudrate);

/***** UART TxRx Functions ********/
void uart_send_byte(char c);
void uart_send_string(const char *s);
void uart_send_packet(const uint8_t *data, uint16_t length);
bool uart_receive_byte(uint8_t *data);
bool uart_receiver_is_ready(void);
bool uart_receive_packet(uint8_t *buffer, uint16_t *length);

/***** */
void uart_send_binary_data(stepper_config *stepper);
void uart_send_data_with_id(uint16_t data_id, const void *data, uint8_t data_size);
void uart_send_16bit_data(uint16_t data_id, int16_t value);
void uart_send_32bit_data(uint16_t data_id, int32_t value);
void uart_send_float_data(uint16_t data_id, float value);
void uart_send_test_binary_data(void);

/*** DMA needs implementation */

/*** UART Stepper data *****/
void uart_send_motor_status(void);
void uart_send_stepper_status(void);
void uart_send_encoder_status(void);
void uart_send_load_cell_status(void);
void uart_send_system_status(void);

//void uart_format_motor_status(motor_status_t *status);
uint16_t uart_calculate_checksum(const uint8_t *data, uint16_t length);
bool uart_verify_checksum(const uint8_t *data, uint16_t length,
                          uint16_t checksum);


/**** UART Debugging *****/
void uart_print_debug(const char *message);
void uart_print_debug_number(uint32_t number);
void uart_print_value(const char *name, int32_t value);
void uart_print_float(const char *name, float value);

void uart_test_basic_transmission(void);
void uart_send_test_pattern(void);
void uart_test_reception(void);
void uart_test_transmission(void);

void uart_process_command(uint8_t command_id, const uint8_t *data,
                          uint8_t data_length);
void uart_process_command_byte(uint8_t byte);
void uart_send_ack(uint8_t command_id, bool success);
#endif