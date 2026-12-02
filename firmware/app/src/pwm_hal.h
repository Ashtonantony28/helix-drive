/* PWM HAL: duty [0, 1] -> centre-aligned timer compare values (DP_PWM_PERIOD_TICKS). On the joint board this
 * writes TIM1 CCR1..3 and MOE; in the HIL build the compare values travel in the ACTUATE frame. */
#ifndef HELIX_PWM_HAL_H
#define HELIX_PWM_HAL_H

#include <stdint.h>

#include "drivectl/drive.h"

void pwm_hal_apply(const dc_out_t *out, uint16_t ccr[3]);

#endif /* HELIX_PWM_HAL_H */
