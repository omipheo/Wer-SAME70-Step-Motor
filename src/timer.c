#include "timer.h"

void timer_init(void)
{
  // SAME70 TC0 Channel 0 Configuration
  // Enable TC0 peripheral clock (already enabled in PMC_Initialize, but ensure
  // it's enabled)
  PMC->PMC_PCER0 |= (1 << ID_TC0_CHANNEL0);

  // Disable TC0 channel 0 before configuration
  TC0->TcChannel[0].TC_CCR = TC_CCR_CLKDIS;

  // Configure TC0 Channel 0
  // TCCLKS: MCK/8 (150MHz/8 = 18.75MHz), WAVE mode, WAVSEL: UP mode with
  // automatic trigger on RC compare TC_CMR_TCCLKS_TIMER_CLOCK2 = MCK/8
  TC0->TcChannel[0].TC_CMR =
      TC_CMR_TCCLKS_TIMER_CLOCK2 | TC_CMR_WAVE_Msk | ((uint32_t)(0x3 << 13U) & (uint32_t)(0x2 << 13U));

  // Set RC register for compare (period)
  // Initial period: 937 ticks at 18.75MHz = ~50us period
  TC0->TcChannel[0].TC_RC = 937;

  // Enable RC compare interrupt
  TC0->TcChannel[0].TC_IER = TC_IER_CPCS_Msk;

  // Enable TC0 interrupt in NVIC
  // TC0_IRQn is defined in same70q21b.h
  NVIC_SetPriority(TC0_IRQn, 2);
  NVIC_EnableIRQ(TC0_IRQn);

  // Don't start timer here - it will be started by timer_start()
}

void timer_set_period(uint32_t period)
{
  // Set RC register for new period
  TC0->TcChannel[0].TC_RC = period;
}

void timer_start(void)
{
  // Enable and start TC0 channel 0
  TC0->TcChannel[0].TC_CCR = TC_CCR_CLKEN_Msk | TC_CCR_SWTRG_Msk;
}

void timer_stop(void)
{
  // Disable TC0 channel 0
  TC0->TcChannel[0].TC_CCR = TC_CCR_CLKDIS_Msk;
}

extern uint32_t ms_tick;

uint32_t millis(void)
{
  uint32_t ms;
  __disable_irq();
  ms = ms_tick;
  __enable_irq();
  return ms;
}

void delay_us(uint32_t us)
{
  // SAME70 MCK runs at 150MHz for DWT cycle counter
  // Calculate cycles needed: 150MHz = 150 cycles per microsecond
  uint32_t cycles = (150 * us);
  uint32_t start = DWT->CYCCNT;
  while ((DWT->CYCCNT - start) < cycles)
    ;

}

void delay_ms(uint32_t ms)
{
  while (ms--)
  {
    delay_us(1000);
  }
}

void timer_interrupt_handler(void)
{
  stepper_update();
  // Read status register to clear interrupt flag
  // SAME70 requires reading TC_SR to clear the interrupt
  volatile uint32_t status = TC0->TcChannel[0].TC_SR;
  (void)status; // Suppress unused variable warning
}

void irq_handler_tc0(void) { timer_interrupt_handler(); }