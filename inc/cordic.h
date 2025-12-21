#ifndef __CORDIC_H__
#define __CORDIC_H__

#include <stdint.h>

#define FIXED_POINT_SHIFT 16
#define FIXED_ONE (1 << FIXED_POINT_SHIFT)

#define CORDIC_ITERATIONS 16
#define CORDIC_GAIN_INV 0.607252935f
#define PI_FIXED 205887
#define HALF_PI_FIXED (PI_FIXED / 2)

static inline int32_t degrees_to_fixed(int32_t degrees)
{
  return (degrees * FIXED_ONE);
}

void cordic_sincos(int32_t angle_fixed, int32_t *sin_val, int32_t *cos_val);
int32_t cordic_sin(int32_t angle_fixed);
int32_t cordic_sin_degrees(int32_t radians_fixed);
int32_t fixed_multiply(int32_t a, int32_t b);
int32_t fixed_divide(int32_t a, int32_t b);

#endif