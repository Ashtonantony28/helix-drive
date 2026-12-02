/* PI, trajectory and encoder unit tests. */
#include <math.h>
#include <zephyr/ztest.h>

#include "drivectl/drive_params.h"
#include "drivectl/encoder.h"
#include "drivectl/pi.h"
#include "drivectl/traj.h"

ZTEST_SUITE(blocks, NULL, NULL, NULL, NULL, NULL);

ZTEST(blocks, test_pi_antiwindup)
{
	dc_pi_t pi;
	dc_pi_init(&pi, 1.0f, 100.0f, 1e-3f);
	float u = 0.0f;
	for (int i = 0; i < 1000; i++) {
		u = dc_pi_step(&pi, 5.0f, 0.0f, -1.0f, 1.0f);
	}
	zassert_equal(u, 1.0f);
	zassert_true(pi.integ < 1.0f + 1e-6f, "integrator wound up: %f", (double)pi.integ);
	u = dc_pi_step(&pi, -0.5f, 0.0f, -1.0f, 1.0f);
	zassert_true(u < 1.0f);
}

ZTEST(blocks, test_traj_limits_no_overshoot)
{
	dc_traj_t t;
	dc_traj_reset(&t, 0.0f);
	const float dt = 1e-3f;
	float vprev = 0.0f;
	float pmax = 0.0f;
	int reached = -1;
	for (int i = 0; i < 2000; i++) {
		dc_traj_step(&t, 1.0f, 2.0f, 10.0f, dt);
		zassert_true(fabsf(t.v) <= 2.0f + 1e-5f);
		zassert_true(fabsf(t.v - vprev) <= (10.0f * dt) + 1e-5f);
		vprev = t.v;
		pmax = fmaxf(pmax, t.p);
		if ((reached < 0) && (t.p == 1.0f)) {
			reached = i;
		}
	}
	zassert_true(pmax <= 1.0f + 1e-6f, "overshoot %f", (double)pmax);
	zassert_within((float)reached * dt, 0.7f, 0.015f);
}

ZTEST(blocks, test_encoder_wrap_and_pll)
{
	dc_enc_t e;
	dc_enc_init(&e);
	const float w = 50.0f;
	double raw_f = (double)DP_ENC_COUNTS - 100.0;
	double last = raw_f;
	for (int i = 0; i < 4000; i++) {
		(void)dc_enc_update(&e, (uint16_t)((uint32_t)raw_f % DP_ENC_COUNTS));
		last = raw_f;
		raw_f += (double)(w * DP_TS / DP_RAD_PER_COUNT);
	}
	zassert_within(e.w_est, w, 0.5f);
	zassert_true(fabs((double)e.counts - last) <= 1.0, "counts %d vs %f", e.counts, last);
}

ZTEST(blocks, test_encoder_standstill_no_drift)
{
	/* float32 regression: a wrapped-angle PLL limit-cycled at standstill; the residual form must not */
	dc_enc_t e;
	dc_enc_init(&e);
	for (int i = 0; i < 20000; i++) {
		(void)dc_enc_update(&e, (uint16_t)(1234U + (uint32_t)(i & 1)));
	}
	zassert_true(fabsf(e.w_est) < 2.0f, "w_est %f", (double)e.w_est);
	zassert_true(fabsf(e.pll_res) < 2.0f);
}
