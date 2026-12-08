/* Joint drive state machine, fault manager and control cascade. Design notes: docs/adr/0003 (MBD flow,
 * back-to-back tolerances) and docs/control.md. Every constant comes from drive_params.h (spec/drive.yaml). */
#include "drivectl/drive.h"

#include <stddef.h>

#include "drivectl/dc_math.h"
#include "drivectl/drive_params.h"
#include "drivectl/foc.h"

#define DT_VEL (DP_TS * (float)DP_VELOCITY_DIV)
#define DT_POS (DP_TS * (float)DP_POSITION_DIV)
#define Q_PER_COUNT (DP_RAD_PER_COUNT / DP_RATIO)
#define OUT_RAD_PER_COUNT (DC_TWO_PI_F / (float)DP_OUT_ENC_COUNTS)

static void enter(dc_drive_t *d, dc_state_t s)
{
	d->state = s;
	d->phase_tick = 0U;
}

static void out_off(dc_out_t *out)
{
	out->pwm_en = false;
	out->duty[0] = DC_HALF_F;
	out->duty[1] = DC_HALF_F;
	out->duty[2] = DC_HALF_F;
}

static void reset_loops(dc_drive_t *d)
{
	dc_pi_reset(&d->pi_d);
	dc_pi_reset(&d->pi_q);
	dc_pi_reset(&d->pi_vel);
	d->iq_ref_hold = DC_ZERO_F;
	d->vel_ref_hold = DC_ZERO_F;
	d->vel_cmd_ramp = DC_ZERO_F;
}

static float joint_q(const dc_drive_t *d)
{
	return ((float)d->enc.counts * Q_PER_COUNT) + d->q_bias;
}

/* Dual-encoder homing: the absolute output encoder fixes the joint angle once, the motor encoder's exact
 * multi-turn count tracks it from then on (q = counts * rad/count / N + q_bias). Absolute accuracy is the
 * output encoder's resolution; resolution and repeatability are the motor encoder's. */
static void home_and_run(dc_drive_t *d, const dc_meas_t *m)
{
	const float q_out = dc_wrap_pi((float)m->enc_out_raw * OUT_RAD_PER_COUNT);
	d->enc.counts = (int32_t)m->enc_raw;
	d->q_bias = q_out - ((float)d->enc.counts * Q_PER_COUNT);
	reset_loops(d);
	const float q = joint_q(d);
	dc_traj_reset(&d->traj, q);
	d->cmd.pos_target = q;
	enter(d, DC_ST_RUN);
}

static uint32_t check_faults(dc_drive_t *d, const dc_meas_t *m, int32_t enc_step)
{
	uint32_t f = 0U;
	const float ic = -(d->t.ia + d->t.ib);
	const float imax = dc_maxf(fabsf(d->t.ia), dc_maxf(fabsf(d->t.ib), fabsf(ic)));
	if (imax > DP_OVERCURRENT) {
		f |= DC_F_OVERCURRENT;
	}
	if (m->vbus < DP_VBUS_MIN) {
		f |= DC_F_UNDERVOLT;
	}
	if (m->vbus > DP_VBUS_MAX) {
		f |= DC_F_OVERVOLT;
	}
	if (m->temp_c >= DP_TEMP_TRIP) {
		f |= DC_F_OVERTEMP;
	}
	if ((!m->enc_valid) || (enc_step > (int32_t)DP_ENC_MAX_STEP) || (enc_step < -(int32_t)DP_ENC_MAX_STEP)) {
		f |= DC_F_ENCODER;
	}
	return f;
}

static float iq_limit(float temp_c)
{
	const float span = DP_TEMP_TRIP - DP_TEMP_DERATE_START;
	const float k = dc_clampf((DP_TEMP_TRIP - temp_c) / span, DC_ZERO_F, DC_ONE_F);
	return DP_IQ_MAX * k;
}

/* Current loop with decoupling feed-forward; returns dq voltages (limited) for theta_e. */
static dc_dq_t current_loop(dc_drive_t *d, float id_ref, float iq_ref, float we, float vbus)
{
	const float vmax = DP_VLIMIT_FRACTION * vbus * DC_INV_SQRT3_F;
	const float ff_d = -we * DP_L_PHASE * d->t.iq;
	const float ff_q = we * ((DP_L_PHASE * d->t.id) + DP_LAMBDA_PM);
	dc_dq_t v;
	v.d = dc_pi_step(&d->pi_d, id_ref - d->t.id, ff_d, -vmax, vmax);
	const float qmax = sqrtf(dc_maxf((vmax * vmax) - (v.d * v.d), DC_ZERO_F));
	v.q = dc_pi_step(&d->pi_q, iq_ref - d->t.iq, ff_q, -qmax, qmax);
	(void)dc_limit_dq(&v, vmax);
	d->t.id_ref = id_ref;
	d->t.iq_ref = iq_ref;
	d->t.vd = v.d;
	d->t.vq = v.q;
	return v;
}

static void outer_loops(dc_drive_t *d, float q, float iq_lim)
{
	const float iq_ff = d->cmd.tau_ff / (DP_RATIO * DP_KT);
	if ((d->phase_tick % DP_POSITION_DIV) == 0U) {
		if (d->cmd.mode == DC_MODE_POSITION) {
			const float tgt = dc_clampf(d->cmd.pos_target, DP_Q_MIN, DP_Q_MAX);
			dc_traj_step(&d->traj, tgt, DP_VMAX_JOINT, DP_AMAX_JOINT, DT_POS);
			const float e = d->traj.p - q;
			if (fabsf(e) > DP_FOLLOWING_ERROR) {
				d->faults |= DC_F_FOLLOWING;
			}
			const float vj = dc_clampf((DP_POS_KP * e) + d->traj.v, -DP_VMAX_JOINT, DP_VMAX_JOINT);
			d->vel_ref_hold = vj * DP_RATIO;
			d->vel_cmd_ramp = d->traj.v;
		} else if (d->cmd.mode == DC_MODE_VELOCITY) {
			float tgt = dc_clampf(d->cmd.vel_target, -DP_VMAX_JOINT, DP_VMAX_JOINT);
			if (((q >= DP_Q_MAX) && (tgt > DC_ZERO_F)) || ((q <= DP_Q_MIN) && (tgt < DC_ZERO_F))) {
				tgt = DC_ZERO_F; /* soft travel limit */
			}
			const float dv = DP_AMAX_JOINT * DT_POS;
			d->vel_cmd_ramp += dc_clampf(tgt - d->vel_cmd_ramp, -dv, dv);
			d->vel_ref_hold = d->vel_cmd_ramp * DP_RATIO;
			dc_traj_reset(&d->traj, q);
			d->traj.v = d->vel_cmd_ramp;
		} else {
			dc_traj_reset(&d->traj, q);
			d->vel_cmd_ramp = DC_ZERO_F;
		}
	}
	if ((d->phase_tick % DP_VELOCITY_DIV) == 0U) {
		if (d->cmd.mode == DC_MODE_TORQUE) {
			dc_pi_reset(&d->pi_vel);
			const float iq_cmd = (d->cmd.tau_target / (DP_RATIO * DP_KT)) + iq_ff;
			d->iq_ref_hold = dc_clampf(iq_cmd, -iq_lim, iq_lim);
		} else {
			d->iq_ref_hold = dc_pi_step(&d->pi_vel, d->vel_ref_hold - d->enc.w_est, iq_ff, -iq_lim, iq_lim);
		}
	}
}

void dc_drive_init(dc_drive_t *d)
{
	*d = (dc_drive_t){0};
	d->state = DC_ST_IDLE;
	d->cmd.mode = DC_MODE_POSITION;
	d->adc_off_a = DP_ADC_MID;
	d->adc_off_b = DP_ADC_MID;
	dc_enc_init(&d->enc);
	dc_pi_init(&d->pi_d, DP_CUR_KP, DP_CUR_KI, DP_TS);
	dc_pi_init(&d->pi_q, DP_CUR_KP, DP_CUR_KI, DP_TS);
	dc_pi_init(&d->pi_vel, DP_VEL_KP, DP_VEL_KI, DT_VEL);
	dc_traj_reset(&d->traj, DC_ZERO_F);
}

void dc_drive_enable(dc_drive_t *d)
{
	d->enable_req = true;
}

void dc_drive_disable(dc_drive_t *d)
{
	d->enable_req = false;
}

bool dc_drive_clear_faults(dc_drive_t *d)
{
	bool left = false;
	d->faults = 0U;
	d->enable_req = false;
	if (d->state == DC_ST_FAULT) {
		enter(d, DC_ST_IDLE);
		left = true;
	}
	return left;
}

void dc_drive_set_cmd(dc_drive_t *d, const dc_cmd_t *cmd)
{
	d->cmd = *cmd;
}

void dc_drive_raise_fault(dc_drive_t *d, uint32_t fault)
{
	d->faults |= fault;
}

void dc_drive_step(dc_drive_t *d, const dc_meas_t *m, dc_out_t *out)
{
	d->tick++;
	d->t.ia = ((float)m->adc_a - d->adc_off_a) * DP_AMPS_PER_COUNT;
	d->t.ib = ((float)m->adc_b - d->adc_off_b) * DP_AMPS_PER_COUNT;
	int32_t step = 0;
	if (m->enc_valid) {
		step = dc_enc_update(&d->enc, m->enc_raw);
	}
	d->faults |= check_faults(d, m, step);

	const float th_m = (float)m->enc_raw * DP_RAD_PER_COUNT;
	const float theta_e = dc_wrap_pi(((float)DP_POLE_PAIRS * th_m) - d->theta_e_off);
	const float q = joint_q(d);
	const float iq_lim = iq_limit(m->temp_c);
	d->t.q = q;
	d->t.qd = d->enc.w_est / DP_RATIO;
	d->t.theta_e = theta_e;
	d->t.iq_limit = iq_lim;

	if ((d->faults != 0U) && (d->state != DC_ST_FAULT)) {
		enter(d, DC_ST_FAULT);
		reset_loops(d);
	}
	if ((!d->enable_req) && (d->state != DC_ST_FAULT) && (d->state != DC_ST_IDLE)) {
		enter(d, DC_ST_IDLE);
		reset_loops(d);
	}

	out_off(out);
	bool entered = false; /* a state was entered this tick: its phase_tick starts at 0 on the next one */
	switch (d->state) {
	case DC_ST_IDLE:
		if (d->enable_req && (d->faults == 0U)) {
			d->adc_sum_a = 0;
			d->adc_sum_b = 0;
			enter(d, DC_ST_CAL_ADC);
			entered = true;
		}
		break;
	case DC_ST_CAL_ADC:
		d->adc_sum_a += m->adc_a;
		d->adc_sum_b += m->adc_b;
		if ((d->phase_tick + 1U) >= DP_ADC_CAL_SAMPLES) {
			d->adc_off_a = (float)d->adc_sum_a / (float)DP_ADC_CAL_SAMPLES;
			d->adc_off_b = (float)d->adc_sum_b / (float)DP_ADC_CAL_SAMPLES;
			reset_loops(d);
			if (d->aligned) {
				home_and_run(d, m); /* PWM stays off this tick */
			} else {
				enter(d, DC_ST_ALIGN);
			}
			entered = true;
		}
		break;
	case DC_ST_ALIGN: {
		/* Lock the rotor to theta_e = 0 with d-axis current, then read the encoder's electrical offset. */
		const dc_dq_t idq = dc_park(dc_clarke(d->t.ia, d->t.ib), DC_ZERO_F, DC_ONE_F);
		d->t.id = idq.d;
		d->t.iq = idq.q;
		const dc_dq_t v = current_loop(d, DP_ALIGN_CURRENT, DC_ZERO_F, DC_ZERO_F, m->vbus);
		dc_svpwm(dc_inv_park(v, DC_ZERO_F, DC_ONE_F), m->vbus, out->duty);
		out->pwm_en = true;
		if ((d->phase_tick + 1U) >= DP_ALIGN_TICKS) {
			d->theta_e_off = dc_wrap_pi((float)DP_POLE_PAIRS * th_m);
			d->aligned = true;
			home_and_run(d, m);
			entered = true;
		}
		break;
	}
	case DC_ST_RUN: {
		const float s = sinf(theta_e);
		const float c = cosf(theta_e);
		const dc_dq_t idq = dc_park(dc_clarke(d->t.ia, d->t.ib), s, c);
		d->t.id = idq.d;
		d->t.iq = idq.q;
		outer_loops(d, q, iq_lim);
		if (d->faults != 0U) {
			enter(d, DC_ST_FAULT);
			reset_loops(d);
			break;
		}
		const float we = (float)DP_POLE_PAIRS * d->enc.w_est;
		const dc_dq_t v = current_loop(d, DC_ZERO_F, d->iq_ref_hold, we, m->vbus);
		const float th_out = theta_e + (we * DP_TS * DP_ANGLE_COMP_TICKS);
		dc_svpwm(dc_inv_park(v, sinf(th_out), cosf(th_out)), m->vbus, out->duty);
		out->pwm_en = true;
		d->t.vel_ref = d->vel_ref_hold;
		d->t.p_ref = d->traj.p;
		break;
	}
	case DC_ST_FAULT:
	default:
		break;
	}
	if (!entered) {
		d->phase_tick++;
	}
}
