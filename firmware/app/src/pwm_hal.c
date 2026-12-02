#include "pwm_hal.h"

#include "drivectl/dc_math.h"
#include "drivectl/drive_params.h"

#define PWM_PHASES (3U)

void pwm_hal_apply(const dc_out_t *out, uint16_t ccr[3])
{
	for (uint32_t i = 0U; i < PWM_PHASES; i++) {
		const float d = out->pwm_en ? dc_clampf(out->duty[i], DC_ZERO_F, DC_ONE_F) : DC_HALF_F;
		ccr[i] = (uint16_t)lroundf(d * (float)DP_PWM_PERIOD_TICKS);
	}
}
