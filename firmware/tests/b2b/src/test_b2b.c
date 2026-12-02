/* Back-to-back on target (ADR 0003): replay the committed reference vectors (vectors/b2b_step.csv, generated
 * from the Python reference controller) through the production library and compare every tick. */
#include <math.h>
#include <zephyr/ztest.h>

#include "b2b_vectors.h"
#include "drivectl/drive.h"

#define DUTY_TOL (5e-3f)
#define IQ_TOL (0.02f)

ZTEST_SUITE(b2b, NULL, NULL, NULL, NULL, NULL);

ZTEST(b2b, test_step_vectors)
{
	static dc_drive_t d;
	dc_drive_init(&d);
	dc_drive_enable(&d);
	float worst_duty = 0.0f;
	float worst_iq = 0.0f;
	for (uint32_t k = 0; k < B2B_N; k++) {
		if (k == B2B_K_STEP) {
			const dc_cmd_t c = {.mode = DC_MODE_POSITION, .pos_target = B2B_CMD_POS};
			dc_drive_set_cmd(&d, &c);
		}
		const dc_meas_t m = {
			.adc_a = b2b_in[k].adc_a,
			.adc_b = b2b_in[k].adc_b,
			.enc_raw = b2b_in[k].enc_raw,
			.enc_out_raw = b2b_in[k].enc_out_raw,
			.enc_valid = true,
			.vbus = B2B_VBUS,
			.temp_c = B2B_TEMP,
		};
		dc_out_t out;
		dc_drive_step(&d, &m, &out);
		zassert_equal((uint8_t)d.state, b2b_out[k].state, "state at tick %u", k);
		zassert_equal(out.pwm_en ? 1U : 0U, b2b_out[k].pwm, "pwm at tick %u", k);
		for (int i = 0; i < 3; i++) {
			worst_duty = fmaxf(worst_duty, fabsf(out.duty[i] - b2b_out[k].duty[i]));
		}
		worst_iq = fmaxf(worst_iq, fabsf(d.t.iq_ref - b2b_out[k].iq_ref));
	}
	TC_PRINT("worst |duty| %.2e (tol %.0e), worst |iq_ref| %.2e A (tol %.0e)\n", (double)worst_duty,
		 (double)DUTY_TOL, (double)worst_iq, (double)IQ_TOL);
	zassert_true(worst_duty <= DUTY_TOL);
	zassert_true(worst_iq <= IQ_TOL);
	zassert_equal(d.state, DC_ST_RUN);
}
