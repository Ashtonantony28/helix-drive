#include "drivectl/encoder.h"

#include "drivectl/dc_math.h"
#include "drivectl/drive_params.h"

#define DC_ENC_HALF ((int32_t)(DP_ENC_COUNTS / 2U))

void dc_enc_init(dc_enc_t *e)
{
	e->counts = 0;
	e->last_raw = 0U;
	e->last_step = 0;
	e->pll_res = DC_ZERO_F;
	e->w_est = DC_ZERO_F;
	e->primed = 0;
}

int32_t dc_enc_update(dc_enc_t *e, uint16_t raw)
{
	int32_t step = 0;
	if (e->primed == 0) {
		e->counts = (int32_t)raw;
		e->pll_res = DC_ZERO_F;
		e->w_est = DC_ZERO_F;
		e->primed = 1;
	} else {
		step = (int32_t)raw - (int32_t)e->last_raw;
		if (step >= DC_ENC_HALF) {
			step -= (int32_t)DP_ENC_COUNTS;
		} else if (step < -DC_ENC_HALF) {
			step += (int32_t)DP_ENC_COUNTS;
		} else {
			/* no wrap */
		}
		e->counts += step;
		/* PLL: critically damped tracking observer (params.py: kp = 2w, ki = w^2). The estimate is kept as a
		 * residual against the exact integer count, so float32 resolution never limits it (a wrapped float
		 * angle loses increments below one ulp and limit-cycles at standstill). */
		e->pll_res -= (float)step;
		const float err = -e->pll_res * DP_RAD_PER_COUNT;
		e->w_est += DP_PLL_KI * DP_TS * err;
		e->pll_res += (DP_TS * (e->w_est + (DP_PLL_KP * err))) / DP_RAD_PER_COUNT;
	}
	e->last_raw = raw;
	e->last_step = step;
	return step;
}
