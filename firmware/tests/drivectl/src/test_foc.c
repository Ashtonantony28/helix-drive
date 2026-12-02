/* FOC transform unit tests (mirror tests/test_ref_ctrl.py). */
#include <math.h>
#include <zephyr/ztest.h>

#include "drivectl/dc_math.h"
#include "drivectl/foc.h"

#define TOL (1e-5f)
#define VBUS (48.0f)

ZTEST_SUITE(foc, NULL, NULL, NULL, NULL, NULL);

ZTEST(foc, test_park_roundtrip)
{
	const float angles[] = {0.0f, 0.7f, -2.5f, 3.1f};
	for (size_t i = 0; i < ARRAY_SIZE(angles); i++) {
		const float s = sinf(angles[i]);
		const float c = cosf(angles[i]);
		const dc_dq_t in = {.d = 1.5f, .q = -0.4f};
		const dc_dq_t out = dc_park(dc_inv_park(in, s, c), s, c);
		zassert_within(out.d, in.d, TOL);
		zassert_within(out.q, in.q, TOL);
	}
}

ZTEST(foc, test_clarke_amplitude_invariant)
{
	const float th = 0.3f;
	const dc_ab_t ab = dc_clarke(cosf(th), cosf(th - (DC_TWO_PI_F / 3.0f)));
	zassert_within(hypotf(ab.a, ab.b), 1.0f, TOL);
}

ZTEST(foc, test_svpwm_linear_and_bounded)
{
	const float vmax = 0.999f * VBUS * DC_INV_SQRT3_F;
	for (int k = 0; k < 63; k++) {
		const float th = 0.1f * (float)k;
		const dc_ab_t v = {.a = vmax * cosf(th), .b = vmax * sinf(th)};
		float duty[3];
		dc_svpwm(v, VBUS, duty);
		const float va = duty[0] * VBUS;
		const float vb = duty[1] * VBUS;
		const float vc = duty[2] * VBUS;
		const float vn = (va + vb + vc) / 3.0f;
		const dc_ab_t back = dc_clarke(va - vn, vb - vn);
		for (int i = 0; i < 3; i++) {
			zassert_true((duty[i] >= 0.0f) && (duty[i] <= 1.0f));
		}
		zassert_within(back.a, v.a, 1e-3f);
		zassert_within(back.b, v.b, 1e-3f);
	}
}

ZTEST(foc, test_limit_dq_d_priority)
{
	dc_dq_t v = {.d = 30.0f, .q = 30.0f};
	zassert_equal(dc_limit_dq(&v, 20.0f), 1);
	zassert_within(v.d, 20.0f, TOL);
	zassert_within(v.q, 0.0f, TOL);
	dc_dq_t w = {.d = 12.0f, .q = 30.0f};
	(void)dc_limit_dq(&w, 20.0f);
	zassert_within(w.q, 16.0f, TOL);
	dc_dq_t ok = {.d = 1.0f, .q = 1.0f};
	zassert_equal(dc_limit_dq(&ok, 20.0f), 0);
}

ZTEST(foc, test_wrap_pi)
{
	zassert_within(dc_wrap_pi(DC_PI_F), -DC_PI_F, TOL);
	zassert_within(dc_wrap_pi(7.0f), 7.0f - DC_TWO_PI_F, TOL);
	zassert_within(dc_wrap_pi(-7.0f), -7.0f + DC_TWO_PI_F, TOL);
}
