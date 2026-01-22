#ifndef __CONFIG_H__
#define __CONFIG_H__

#include <stdbool.h>
#include "same70q21.h"

/*  Create a pio header and have these defines live there */
#define PIO_PinSetOutput(port, pin)  \
  do                                 \
  {                                  \
    (port)->PIO_OER = (1U << (pin)); \
    (port)->PIO_PER = (1U << (pin)); \
  } while (0)

#define PIO_PinSet(port, pin) \
  do                          \
  {                           \
    (port)->PIO_SODR = (1UL << (pin));\
  } while(0)

#define PIO_PinClear(port, pin)          \
  do                                 \
  {                                  \
    (port)->PIO_CODR = (1UL << (pin)); \
  } while (0)

#define PIO_PinSetInput(port, pin)      \
  do                                \
  {                                 \
    (port)->PIO_ODR = (1UL << (pin)); \
    (port)->PIO_PER  = (1UL << (pin)); \
  } while (0)

#define PIO_PinToggle(port, pin)             \
  do                                     \
  {                                      \
    if ((port)->PIO_ODSR & (1UL << (pin))) \
      (port)->PIO_CODR = (1UL << (pin));   \
    else                                 \
      (port)->PIO_SODR = (1UL << (pin));   \
  } while (0)

#define PIO_PinGet(port, pin) (((port)->PIO_PDSR & (1UL << (pin))) ? true : false)

#define PIO_PinSetPullUp(port, pin)      \
  do                                 \
  {                                  \
    (port)->PIO_PUER = (1UL << (pin)); \
  } while (0)

#define PIO_PinDisablePull(port, pin)    \
  do                                 \
  {                                  \
    (port)->PIO_PUDR = (1UL << (pin)); \
  } while (0)

#endif