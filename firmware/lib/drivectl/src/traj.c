#include "drivectl/traj.h"

#include "drivectl/dc_math.h"

#define DC_TWO_F (2.0f)
#define DC_QUARTER_F (0.25f)

void dc_traj_reset(dc_traj_t *t, float p)
{
	t->p = p;
	t->v = DC_ZERO_F;
}

void dc_traj_step(dc_traj_t *t, float target, float vmax, float amax, float dt)
{
	const float e = target - t->p;
	const float dv = amax * dt;
	if (dv <= DC_ZERO_F) {
		t->v = DC_ZERO_F; /* invalid limits: hold (amax and dt come from drive_params.h, both > 0) */
	} else if ((fabsf(e) <= (dv * dt)) && (fabsf(t->v) <= dv)) {
		t->p = target;
		t->v = DC_ZERO_F;
	} else {
		/* discrete braking curve: the largest v = n*dv whose stopping distance dv*dt*n(n+1)/2 fits in |e| */
		const float vbrake = dv * (sqrtf(DC_QUARTER_F + ((DC_TWO_F * fabsf(e)) / (dv * dt))) - DC_HALF_F);
		const float v_des = dc_signf(e) * dc_minf(vmax, vbrake);
		t->v += dc_clampf(v_des - t->v, -dv, dv);
		t->p += t->v * dt;
	}
}
