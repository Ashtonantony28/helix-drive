/* Joint drive: state machine, fault manager and the current/velocity/position cascade.
 *
 * dc_drive_step() is called once per current-loop tick (DP_F_CURRENT Hz) from the ADC-complete context
 * with the latest measurements and returns the PWM duties to apply on the next PWM period. It has no
 * dependencies beyond <math.h> so the same code runs in Zephyr, on the host (SIL, ctypes) and in tests.
 */
#ifndef DRIVECTL_DRIVE_H
#define DRIVECTL_DRIVE_H

#include <stdbool.h>
#include <stdint.h>

#include "drivectl/encoder.h"
#include "drivectl/pi.h"
#include "drivectl/traj.h"

typedef enum {
	DC_ST_IDLE = 0,
	DC_ST_CAL_ADC = 1,
	DC_ST_ALIGN = 2,
	DC_ST_RUN = 3,
	DC_ST_FAULT = 4,
} dc_state_t;

typedef enum {
	DC_MODE_POSITION = 0,
	DC_MODE_VELOCITY = 1,
	DC_MODE_TORQUE = 2,
} dc_mode_t;

/* Fault bits (latched until dc_drive_clear_faults with the cause gone). */
#define DC_F_OVERCURRENT (1U << 0)
#define DC_F_UNDERVOLT   (1U << 1)
#define DC_F_OVERVOLT    (1U << 2)
#define DC_F_OVERTEMP    (1U << 3)
#define DC_F_ENCODER     (1U << 4)
#define DC_F_FOLLOWING   (1U << 5)
#define DC_F_COMMS       (1U << 6)
#define DC_F_INTERNAL    (1U << 7)

typedef struct {
	int16_t adc_a;        /* phase A current, raw ADC counts */
	int16_t adc_b;        /* phase B current, raw ADC counts */
	uint16_t enc_raw;     /* motor encoder, 0 .. DP_ENC_COUNTS-1 */
	uint16_t enc_out_raw; /* output encoder, 0 .. DP_OUT_ENC_COUNTS-1 (joint angle, wrapped) */
	bool enc_valid;
	float vbus;           /* V */
	float temp_c;         /* winding temperature, degC */
} dc_meas_t;

typedef struct {
	dc_mode_t mode;
	float pos_target;     /* joint rad */
	float vel_target;     /* joint rad/s */
	float tau_target;     /* joint N*m (torque mode) */
	float tau_ff;         /* joint N*m feed-forward (all modes) */
} dc_cmd_t;

typedef struct {
	bool pwm_en;
	float duty[3];
} dc_out_t;

typedef struct {
	float ia;             /* A */
	float ib;             /* A */
	float id;             /* A */
	float iq;             /* A */
	float vd;             /* V */
	float vq;             /* V */
	float id_ref;         /* A */
	float iq_ref;         /* A */
	float vel_ref;        /* motor rad/s */
	float q;              /* joint rad */
	float qd;             /* joint rad/s (PLL) */
	float p_ref;          /* joint rad (trajectory) */
	float theta_e;        /* rad */
	float iq_limit;       /* A, after thermal derating */
} dc_telem_t;

typedef struct {
	dc_state_t state;
	uint32_t faults;
	uint32_t tick;
	uint32_t phase_tick;  /* ticks spent in the current state */
	bool enable_req;
	dc_cmd_t cmd;
	/* calibration */
	int32_t adc_sum_a;
	int32_t adc_sum_b;
	float adc_off_a;
	float adc_off_b;
	float theta_e_off;
	float q_bias;         /* joint rad, from dual-encoder homing */
	bool aligned;
	/* estimators and loops */
	dc_enc_t enc;
	dc_pi_t pi_d;
	dc_pi_t pi_q;
	dc_pi_t pi_vel;
	dc_traj_t traj;
	float vel_cmd_ramp;   /* joint rad/s, velocity-mode ramp */
	float iq_ref_hold;    /* A, from the velocity loop or torque mode */
	float vel_ref_hold;   /* motor rad/s, from the position loop */
	dc_telem_t t;
} dc_drive_t;

void dc_drive_init(dc_drive_t *d);
void dc_drive_step(dc_drive_t *d, const dc_meas_t *m, dc_out_t *out);

void dc_drive_enable(dc_drive_t *d);
void dc_drive_disable(dc_drive_t *d);
/* Clears latched faults; returns true if the drive left FAULT. */
bool dc_drive_clear_faults(dc_drive_t *d);
void dc_drive_set_cmd(dc_drive_t *d, const dc_cmd_t *cmd);
/* Raise a fault from outside the control step (comms supervisor, watchdog early warning). */
void dc_drive_raise_fault(dc_drive_t *d, uint32_t fault);

#endif /* DRIVECTL_DRIVE_H */
