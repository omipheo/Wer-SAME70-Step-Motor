#include "uart.h"
#include "same70q21.h"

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
}

void uart_write_byte(char c)
{
  while (0 == (USART1->US_CSR & US_CSR_TXEMPTY))
    ;
  USART1->US_THR = c;
}

void uart_write_string(char *s)
{
  while (*s)
    uart_write_byte(*s++);
}