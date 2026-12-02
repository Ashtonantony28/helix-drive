/* FOC transforms. ADR 0001: amplitude-invariant Clarke; theta_e measured from phase A toward B. */
#include "drivectl/foc.h"

#include "drivectl/dc_math.h"

#define DC_TWO_F (2.0f)

dc_ab_t dc_clarke(float ia, float ib)
{
	dc_ab_t r;
	r.a = ia;
	r.b = (ia + (DC_TWO_F * ib)) * DC_INV_SQRT3_F;
	return r;
}

dc_dq_t dc_park(dc_ab_t x, float s, float c)
{
	dc_dq_t r;
	r.d = (x.a * c) + (x.b * s);
	r.q = (x.b * c) - (x.a * s);
	return r;
}

dc_ab_t dc_inv_park(dc_dq_t x, float s, float c)
{
	dc_ab_t r;
	r.a = (x.d * c) - (x.q * s);
	r.b = (x.d * s) + (x.q * c);
	return r;
}

void dc_svpwm(dc_ab_t v, float vbus, float duty[3])
{
	/* inverse Clarke to phase voltages */
	const float va = v.a;
	const float vb = (-DC_HALF_F * v.a) + (DC_HALF_F * DC_SQRT3_F * v.b);
	const float vc = (-DC_HALF_F * v.a) - (DC_HALF_F * DC_SQRT3_F * v.b);
	const float vmax = dc_maxf(va, dc_maxf(vb, vc));
	const float vmin = dc_minf(va, dc_minf(vb, vc));
	const float voff = -DC_HALF_F * (vmax + vmin);
	const float inv = (vbus > DC_ZERO_F) ? (DC_ONE_F / vbus) : DC_ZERO_F;

	duty[0] = dc_clampf(DC_HALF_F + ((va + voff) * inv), DC_ZERO_F, DC_ONE_F);
	duty[1] = dc_clampf(DC_HALF_F + ((vb + voff) * inv), DC_ZERO_F, DC_ONE_F);
	duty[2] = dc_clampf(DC_HALF_F + ((vc + voff) * inv), DC_ZERO_F, DC_ONE_F);
}

int dc_limit_dq(dc_dq_t *v, float vmax)
{
	int limited = 0;
	if (v->d > vmax) {
		v->d = vmax;
		limited = 1;
	} else if (v->d < -vmax) {
		v->d = -vmax;
		limited = 1;
	} else {
		/* d within range */
	}
	const float qmax = sqrtf(dc_maxf((vmax * vmax) - (v->d * v->d), DC_ZERO_F));
	if (v->q > qmax) {
		v->q = qmax;
		limited = 1;
	} else if (v->q < -qmax) {
		v->q = -qmax;
		limited = 1;
	} else {
		/* q within range */
	}
	return limited;
}
