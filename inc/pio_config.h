#ifndef __CONFIG_H__
#define __CONFIG_H__

#include <stdbool.h>
#include "same70q21.h"

/*  Create a pio header and have these defines live there */
#define PORTA_PinSetOutput(pin)           \
  do                                     \
  {                                      \
    PIOA->PIO_OER = (1UL << (pin)); \
    PIOA->PIO_PER = (1UL << (pin)); \
  } while (0)

#define PORTA_PinSet(pin)                  \
  do                                      \
  {                                       \
    PIOA->PIO_SODR = (1UL << (pin)); \
  } while (0)

#define PORTA_PinClear(pin)                \
  do                                      \
  {                                       \
    PIOA->PIO_CODR = (1UL << (pin)); \
  } while (0)

#define PORTA_PinSetInput(pin)            \
  do                                     \
  {                                      \
    PIOA->PIO_ODR = (1UL << (pin)); \
    PIOA->PIO_PER = (1UL << (pin)); \
  } while (0)

#define PORTA_PinToggle(pin)                   \
  do                                          \
  {                                           \
    if (PIOA->PIO_ODSR & (1UL << (pin))) \
      PIOA->PIO_CODR = (1UL << (pin));   \
    else                                      \
      PIOA->PIO_SODR = (1UL << (pin));   \
  } while (0)

#define PORTA_PinGet(pin) ((PIOA->PIO_PDSR & (1UL << (pin))) ? true : false)

#define PORTA_PinSetPullUp(pin)            \
  do                                      \
  {                                       \
    PIOA->PIO_PUER = (1UL << (pin)); \
  } while (0)

#define PORTA_PinDisablePull(pin)          \
  do                                      \
  {                                       \
    PIOA->PIO_PUDR = (1UL << (pin)); \
  } while (0)

/********************** PIOB *******************************/
#define PORTB_PinSetOutput(pin)          \
  do                                     \
  {                                      \
    PIOB->PIO_OER = (1UL << (pin)); \
    PIOB->PIO_PER = (1UL << (pin)); \
  } while (0)

#define PORTB_PinSet(pin)                 \
  do                                      \
  {                                       \
    PIOB->PIO_SODR = (1UL << (pin)); \
  } while (0)

#define PORTB_PinClear(pin)               \
  do                                      \
  {                                       \
    PIOB->PIO_CODR = (1UL << (pin)); \
  } while (0)

#define PORTB_PinSetInput(pin)           \
  do                                     \
  {                                      \
    PIOB->PIO_ODR = (1UL << (pin)); \
    PIOB->PIO_PER = (1UL << (pin)); \
  } while (0)

#define PORTB_PinToggle(pin)                  \
  do                                          \
  {                                           \
    if (PIOB->PIO_ODSR & (1UL << (pin))) \
      PIOB->PIO_CODR = (1UL << (pin));   \
    else                                      \
      PIOB->PIO_SODR = (1UL << (pin));   \
  } while (0)

#define PORTB_PinGet(pin) \
  ((PIOB->PIO_PDSR & (1UL << (pin))) ? true : false)

#define PORTB_PinSetPullUp(pin)           \
  do                                      \
  {                                       \
    PIOB->PIO_PUER = (1UL << (pin)); \
  } while (0)
#define PORTB_PinDisablePull(pin)         \
  do                                      \
  {                                       \
    PIOB->PIO_PUDR = (1UL << (pin)); \
  } while (0)

#endif