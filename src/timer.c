#include "timer.h"

void timer_init(uint32_t timer_instance)
{
  // SAME70 TC0 Channel 0 Configuration
  // Enable TC0 peripheral clock (already enabled in PMC_Initialize, but ensure
  // it's enabled)
  switch(timer_instance){
    case TIMER0:
      PMC->PMC_PCER0 |= (1 << ID_TC0_CHANNEL0);
      TC0->TcChannel[0].TC_CCR = TC_CCR_CLKDIS;
      TC0->TcChannel[0].TC_CMR =
          TC_CMR_TCCLKS_TIMER_CLOCK2 | TC_CMR_WAVE_Msk | ((uint32_t)(0x3 << 13U) & (uint32_t)(0x2 << 13U));
      TC0->TcChannel[0].TC_RC = 937;
      TC0->TcChannel[0].TC_IER = TC_IER_CPCS_Msk;
      NVIC_SetPriority(TC0_IRQn, 2);
      NVIC_EnableIRQ(TC0_IRQn);
      break;
    
    case TIMER1:
      PMC->PMC_PCER0 |= (1 << ID_TC1_CHANNEL0);
      TC1->TcChannel[0].TC_CCR = TC_CCR_CLKDIS;
      TC1->TcChannel[0].TC_CMR =
          TC_CMR_TCCLKS_TIMER_CLOCK2 | TC_CMR_WAVE_Msk | ((uint32_t)(0x3 << 13U) & (uint32_t)(0x2 << 13U));
      TC1->TcChannel[0].TC_RC = 937;
      TC1->TcChannel[0].TC_IER = TC_IER_CPCS_Msk;
      NVIC_SetPriority(TC3_IRQn, 2);
      NVIC_EnableIRQ(TC3_IRQn);
      break;
    
    default:
      break;
  }
}

void timer_set_period(uint32_t timer_instance, uint32_t period)
{
  if(timer_instance == TIMER0){
    // Set RC register for new period
    TC0->TcChannel[0].TC_RC = period;
  }else if(timer_instance == TIMER1){
    TC1->TcChannel[0].TC_RC = period;
  }
}

void timer_start(uint32_t timer_instance)
{
  if (timer_instance == TIMER0)
  {
    // Enable and start TC0 channel 0
    TC0->TcChannel[0].TC_CCR = TC_CCR_CLKEN_Msk | TC_CCR_SWTRG_Msk;
  }
  else if (timer_instance == TIMER1)
  {
    // Enable and start TC0 channel 0
    TC1->TcChannel[0].TC_CCR = TC_CCR_CLKEN_Msk | TC_CCR_SWTRG_Msk;
  }
  
}

void timer_stop(uint32_t timer_instance)
{
  if(timer_instance == TIMER0){
    // Disable TC0 channel 0
    TC0->TcChannel[0].TC_CCR = TC_CCR_CLKDIS_Msk;
  }
  else if(timer_instance == TIMER1){
    TC1->TcChannel[0].TC_CCR = TC_CCR_CLKDIS_Msk;
  }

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

extern stepper_config stepper1;

void timer_interrupt_handler(void)
{
  stepper_update(stepper1);
  // Read status register to clear interrupt flag
  // SAME70 requires reading TC_SR to clear the interrupt
  volatile uint32_t status = TC0->TcChannel[0].TC_SR;
  (void)status; // Suppress unused variable warning
}

void irq_handler_tc0(void) { timer_interrupt_handler(); }

void irq_handler_tc3(void){
  volatile uint32_t status = TC0->TcChannel[0].TC_SR;
  (void)status; // Suppress unused variable warning
}