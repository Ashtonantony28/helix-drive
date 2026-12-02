/* Velocity- and acceleration-limited setpoint generator (time-optimal square-root braking curve). */
#ifndef DRIVECTL_TRAJ_H
#define DRIVECTL_TRAJ_H

typedef struct {
	float p;   /* reference position */
	float v;   /* reference velocity */
} dc_traj_t;

void dc_traj_reset(dc_traj_t *t, float p);
void dc_traj_step(dc_traj_t *t, float target, float vmax, float amax, float dt);

#endif /* DRIVECTL_TRAJ_H */
