/* PI controller with clamping (conditional integration) anti-windup. */
#ifndef DRIVECTL_PI_H
#define DRIVECTL_PI_H

typedef struct {
	float kp;
	float ki;   /* continuous integral gain; discrete step uses ki * ts */
	float ts;
	float integ;
} dc_pi_t;

void dc_pi_init(dc_pi_t *pi, float kp, float ki, float ts);
void dc_pi_reset(dc_pi_t *pi);
/* u = kp*err + integ + ff, clamped to [lo, hi]. The integrator only advances when that does not drive
 * the output further into saturation. */
float dc_pi_step(dc_pi_t *pi, float err, float ff, float lo, float hi);

#endif /* DRIVECTL_PI_H */
