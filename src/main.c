#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include "same70q21.h"
#include "sys_init.h"
#include "uart.h"

#define BUADRATE  115200

int main(void){
  sys_init();
  uart_init(BUADRATE);

  uart_write_string("\r\nStepMotorSAME70Port!\r\n");

  while(1);
}