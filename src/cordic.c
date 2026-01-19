#include "cordic.h"

const int32_t cordic_atan_table[CORDIC_ITERATIONS] = {
    51471, 30385, 16054, 8149, 4090, 2045, 1023, 512,
    256, 128, 64, 32, 16, 8, 4, 2};

void cordic_sincos(int32_t angle_fixed, int32_t *sin_val, int32_t *cos_val)
{

  int32_t z = angle_fixed;
  int32_t sign = 1;

  // Normalize to range [-PI, PI]
  // Since input is 0 to 2PI, we just need to check if > PI
  if (z > PI_FIXED)
  {
    z -= (PI_FIXED * 2);
  }

  // Now z is in [-PI, PI]
  // Map to [-PI/2, PI/2] for CORDIC convergence
  if (z > HALF_PI_FIXED)
  {
    z -= PI_FIXED;
    sign = -1;
  }
  else if (z < -HALF_PI_FIXED)
  {
    z += PI_FIXED;
    sign = -1;
  }

  int32_t x = (int32_t)(CORDIC_GAIN_INV * FIXED_ONE);
  int32_t y = 0;
  int32_t x_new, y_new;

  for (int i = 0; i < CORDIC_ITERATIONS; i++)
  {
    if (z >= 0)
    {
      x_new = x - (y >> i);
      y_new = y + (x >> i);
      z -= cordic_atan_table[i];
    }
    else
    {
      x_new = x + (y >> i);
      y_new = y - (x >> i);
      z += cordic_atan_table[i];
    }
    x = x_new;
    y = y_new;
  }

  *cos_val = x * sign;
  *sin_val = y * sign;
}

int32_t fixed_multiply(int32_t a, int32_t b)
{
  int64_t result = ((int64_t)a * (int64_t)b) >> FIXED_POINT_SHIFT;
  return (int32_t)result;
}

int32_t fixed_divide(int32_t a, int32_t b)
{
  if (b == 0)
    return 0;
  int64_t result = ((int64_t)a << FIXED_POINT_SHIFT) / (int64_t)b;
  return (int32_t)result;
}

int32_t cordic_sin(int32_t angle_fixed)
{
  int32_t sin_val, cos_val;
  cordic_sincos(angle_fixed, &sin_val, &cos_val);
  return sin_val;
}

int32_t cordic_sin_degrees(int32_t radians_fixed)
{
  return cordic_sin(radians_fixed);
}