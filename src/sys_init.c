#include "sys_init.h"

static volatile uint32_t ms_tick;

void sys_init(void)
{
  watchdog_disable();

  // Set flash wait states to maximum for 150 MHz operation
  EFC->EEFC_FMR = EEFC_FMR_FWS(5) | EEFC_FMR_CLOE;

  clock_init();
  dwt_init();
  pio_init();

  // Disable altenate functions on some pins
  MATRIX->CCFG_SYSIO |= CCFG_SYSIO_SYSIO4;

  Systick_init();
  Systick_en();
}

void pio_init(void){
  // Enable PIOA, PIOB, PIOC, PIOD and PIOE
  PMC->PMC_PCER0 = PMC_PCER0_PID10 | PMC_PCER0_PID11 | PMC_PCER0_PID12 |
                   PMC_PCER0_PID16 | PMC_PCER0_PID17;
}

void watchdog_disable(void){
  // Disable watchdog
  WDT->WDT_MR = WDT_MR_WDDIS;
}

void clock_init(void){
  // Enable 12 MHz Xtal
  PMC->CKGR_MOR = CKGR_MOR_KEY_PASSWD | CKGR_MOR_MOSCXTST(8) |
                  CKGR_MOR_MOSCRCEN | CKGR_MOR_MOSCXTEN;
  while (!(PMC->PMC_SR & PMC_SR_MOSCXTS))
    ;

  PMC->CKGR_MOR = CKGR_MOR_KEY_PASSWD | CKGR_MOR_MOSCXTST(8) |
                  CKGR_MOR_MOSCRCEN | CKGR_MOR_MOSCXTEN | CKGR_MOR_MOSCSEL;
  while (!(PMC->PMC_SR & PMC_SR_MOSCSELS))
    ;

  // Setup PLL (12 MHz * 25 = 300 MHz)
  PMC->CKGR_PLLAR = CKGR_PLLAR_ONE | CKGR_PLLAR_MULA(25 - 1) |
                    CKGR_PLLAR_PLLACOUNT(0x3f) | CKGR_PLLAR_DIVA(1);
  while (!(PMC->PMC_SR & PMC_SR_LOCKA))
    ;

  // Switch main clock to PLL (two step process)
  PMC->PMC_MCKR = PMC_MCKR_CSS_MAIN_CLK | PMC_MCKR_MDIV_PCK_DIV2;
  while (!(PMC->PMC_SR & PMC_SR_MCKRDY))
    ;

  PMC->PMC_MCKR = PMC_MCKR_CSS_PLLA_CLK | PMC_MCKR_MDIV_PCK_DIV2;
  while (!(PMC->PMC_SR & PMC_SR_MCKRDY))
    ;
}

void dwt_init(void){
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  if((DWT->CTRL >> DWT_CTRL_NOCYCCNT_Pos) & 1)
    return;

  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void Systick_init(void){
  /*  For 1ms tick: reload = (150000000 / 1000) - 1 = 149999  */
  uint32_t reload = (F_CPU / 1000) - 1;

  /*  Disable Systick before configuration  */
  SysTick->CTRL = 0;

  SysTick->LOAD = reload & SysTick_LOAD_RELOAD_Msk;
  SysTick->VAL = 0;

  /*  Enable SysTick with processor clock (MCK) and interrupt */
  SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk;

  NVIC_SetPriority(SysTick_IRQn, 3);
}

void Systick_en(void){
  SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
}

void irq_handler_sys_tick (void){
  ms_tick++;
}