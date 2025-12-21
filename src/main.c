#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include "same70q21.h"
#include "sys_init.h"
#include "uart.h"
#include "timer.h"

#define BUADRATE  115200

int main(void){
  sys_init();
  uart_init(BUADRATE);

  while(1){
    /*  Testing the delay function  */
    uart_send_string("\r\nStepMotorSAME70Port!\r\n");
    delay_ms(500);
  }
}