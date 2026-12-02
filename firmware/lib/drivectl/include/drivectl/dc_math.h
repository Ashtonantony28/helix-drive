/* Small math helpers shared by the drive library. C11, no libc beyond <math.h>. */
#ifndef DRIVECTL_DC_MATH_H
#define DRIVECTL_DC_MATH_H

#include <math.h>
#include <stdint.h>

#define DC_PI_F      (3.14159265358979f)
#define DC_TWO_PI_F  (6.28318530717959f)
#define DC_SQRT3_F   (1.73205080756888f)
#define DC_INV_SQRT3_F (0.577350269189626f)
#define DC_HALF_F    (0.5f)
#define DC_ONE_F     (1.0f)
#define DC_ZERO_F    (0.0f)

static inline float dc_clampf(float x, float lo, float hi)
{
	float r = x;
	if (r < lo) {
		r = lo;
	} else if (r > hi) {
		r = hi;
	} else {
		/* in range */
	}
	return r;
}

/* Wrap an angle to [-pi, pi). */
static inline float dc_wrap_pi(float a)
{
	float r = a - (DC_TWO_PI_F * floorf((a + DC_PI_F) / DC_TWO_PI_F));
	return r;
}

static inline float dc_signf(float x)
{
	float r = DC_ZERO_F;
	if (x > DC_ZERO_F) {
		r = DC_ONE_F;
	} else if (x < DC_ZERO_F) {
		r = -DC_ONE_F;
	} else {
		/* zero */
	}
	return r;
}

static inline float dc_maxf(float a, float b)
{
	return (a > b) ? a : b;
}

static inline float dc_minf(float a, float b)
{
	return (a < b) ? a : b;
}

#endif /* DRIVECTL_DC_MATH_H */
