#include "drivectl/pi.h"

#include <stdbool.h>

#include "drivectl/dc_math.h"

void dc_pi_init(dc_pi_t *pi, float kp, float ki, float ts)
{
	pi->kp = kp;
	pi->ki = ki;
	pi->ts = ts;
	pi->integ = DC_ZERO_F;
}

void dc_pi_reset(dc_pi_t *pi)
{
	pi->integ = DC_ZERO_F;
}

float dc_pi_step(dc_pi_t *pi, float err, float ff, float lo, float hi)
{
	const float cand = pi->integ + (pi->ki * pi->ts * err);
	const float u_cand = (pi->kp * err) + cand + ff;
	const bool wind_up = ((u_cand > hi) && (err > DC_ZERO_F)) || ((u_cand < lo) && (err < DC_ZERO_F));
	if (!wind_up) {
		pi->integ = cand;
	}
	return dc_clampf((pi->kp * err) + pi->integ + ff, lo, hi);
}
