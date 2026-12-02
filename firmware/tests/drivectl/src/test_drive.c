/* Drive state machine and fault manager tests (open loop: the plant is the Python twin's job). */
#include <zephyr/ztest.h>

#include "drivectl/drive.h"
#include "drivectl/dc_math.h"
#include "drivectl/drive_params.h"

static dc_drive_t d;

static dc_meas_t idle_meas(void)
{
	dc_meas_t m = {
		.adc_a = (int16_t)DP_ADC_MID,
		.adc_b = (int16_t)DP_ADC_MID,
		.enc_raw = 1000U,
		.enc_out_raw = 12288U, /* -pi/2 */
		.enc_valid = true,
		.vbus = 48.0f,
		.temp_c = 25.0f,
	};
	return m;
}

static void before(void *f)
{
	ARG_UNUSED(f);
	dc_drive_init(&d);
}

ZTEST_SUITE(drive, NULL, NULL, before, NULL, NULL);

static void run_ticks(uint32_t n, const dc_meas_t *m, dc_out_t *out)
{
	for (uint32_t i = 0; i < n; i++) {
		dc_drive_step(&d, m, out);
	}
}

ZTEST(drive, test_idle_bridge_off)
{
	dc_meas_t m = idle_meas();
	dc_out_t out;
	run_ticks(10, &m, &out);
	zassert_equal(d.state, DC_ST_IDLE);
	zassert_false(out.pwm_en);
	zassert_equal(out.duty[0], 0.5f);
}

ZTEST(drive, test_enable_sequence_and_adc_offset)
{
	dc_meas_t m = idle_meas();
	m.adc_a = (int16_t)(DP_ADC_MID + 7U);
	m.adc_b = (int16_t)(DP_ADC_MID - 5U);
	dc_out_t out;
	dc_drive_enable(&d);
	run_ticks(1, &m, &out);
	zassert_equal(d.state, DC_ST_CAL_ADC);
	run_ticks(DP_ADC_CAL_SAMPLES, &m, &out);
	zassert_equal(d.state, DC_ST_ALIGN);
	zassert_within(d.adc_off_a, DP_ADC_MID + 7.0f, 1e-3f);
	zassert_within(d.adc_off_b, DP_ADC_MID - 5.0f, 1e-3f);
	run_ticks(DP_ALIGN_TICKS, &m, &out);
	zassert_equal(d.state, DC_ST_RUN);
	zassert_true(d.aligned);
	/* homed to the output encoder: -pi/2 (telemetry refreshes on the next tick) */
	run_ticks(1, &m, &out);
	zassert_within(d.t.q, -1.5708f, 1e-3f);
}

ZTEST(drive, test_faults_latch_and_clear)
{
	dc_meas_t m = idle_meas();
	dc_out_t out;
	m.vbus = 30.0f;
	run_ticks(1, &m, &out);
	zassert_equal(d.state, DC_ST_FAULT);
	zassert_true((d.faults & DC_F_UNDERVOLT) != 0U);
	m.vbus = 48.0f;
	run_ticks(5, &m, &out);
	zassert_equal(d.state, DC_ST_FAULT, "fault must stay latched");
	zassert_true(dc_drive_clear_faults(&d));
	run_ticks(1, &m, &out);
	zassert_equal(d.state, DC_ST_IDLE);
}

static uint32_t fault_after(dc_meas_t m)
{
	dc_out_t out;
	dc_drive_init(&d);
	dc_meas_t ok = idle_meas();
	run_ticks(2, &ok, &out);
	run_ticks(1, &m, &out);
	zassert_false(out.pwm_en, "bridge must be off in FAULT");
	return d.faults;
}

ZTEST(drive, test_each_fault_source)
{
	dc_meas_t m = idle_meas();
	m.vbus = 60.0f;
	zassert_equal(fault_after(m), DC_F_OVERVOLT);
	m = idle_meas();
	m.temp_c = DP_TEMP_TRIP;
	zassert_equal(fault_after(m), DC_F_OVERTEMP);
	m = idle_meas();
	m.enc_valid = false;
	zassert_equal(fault_after(m), DC_F_ENCODER);
	m = idle_meas();
	m.enc_raw = (uint16_t)(1000U + DP_ENC_MAX_STEP + 1U);
	zassert_equal(fault_after(m), DC_F_ENCODER, "implausible encoder jump");
	m = idle_meas();
	m.adc_a = (int16_t)(DP_ADC_MID + (uint32_t)(DP_OVERCURRENT / DP_AMPS_PER_COUNT) + 2U);
	zassert_equal(fault_after(m), DC_F_OVERCURRENT);
}

ZTEST(drive, test_external_fault_and_disable)
{
	dc_meas_t m = idle_meas();
	dc_out_t out;
	dc_drive_enable(&d);
	run_ticks(10, &m, &out);
	zassert_equal(d.state, DC_ST_CAL_ADC);
	dc_drive_disable(&d);
	run_ticks(1, &m, &out);
	zassert_equal(d.state, DC_ST_IDLE);
	dc_drive_raise_fault(&d, DC_F_COMMS);
	run_ticks(1, &m, &out);
	zassert_equal(d.state, DC_ST_FAULT);
	zassert_true((d.faults & DC_F_COMMS) != 0U);
}

ZTEST(drive, test_thermal_derate)
{
	dc_meas_t m = idle_meas();
	dc_out_t out;
	m.temp_c = 0.5f * (DP_TEMP_DERATE_START + DP_TEMP_TRIP);
	run_ticks(1, &m, &out);
	zassert_within(d.t.iq_limit, 0.5f * DP_IQ_MAX, 1e-3f);
	m.temp_c = 25.0f;
	run_ticks(1, &m, &out);
	zassert_within(d.t.iq_limit, DP_IQ_MAX, 1e-6f);
}

/* Bring the drive to RUN with a static rotor (open loop) and return the measurement used. */
static dc_meas_t to_run(dc_out_t *out)
{
	dc_meas_t m = idle_meas();
	dc_drive_enable(&d);
	run_ticks(1U + DP_ADC_CAL_SAMPLES + DP_ALIGN_TICKS + 1U, &m, out);
	zassert_equal(d.state, DC_ST_RUN);
	return m;
}

ZTEST(drive, test_torque_mode_feedforward_and_limit)
{
	dc_out_t out;
	dc_meas_t m = to_run(&out);
	const dc_cmd_t c = {.mode = DC_MODE_TORQUE, .tau_target = 5.0f, .tau_ff = 1.0f};
	dc_drive_set_cmd(&d, &c);
	run_ticks(DP_VELOCITY_DIV, &m, &out);
	zassert_within(d.t.iq_ref, 6.0f / (DP_RATIO * DP_KT), 1e-3f);
	zassert_true(out.pwm_en);
	const dc_cmd_t big = {.mode = DC_MODE_TORQUE, .tau_target = 1000.0f};
	dc_drive_set_cmd(&d, &big);
	run_ticks(DP_VELOCITY_DIV, &m, &out);
	zassert_within(d.t.iq_ref, DP_IQ_MAX, 1e-4f, "torque command must clamp at iq_max");
}

ZTEST(drive, test_velocity_mode_ramp_and_soft_limit)
{
	dc_out_t out;
	dc_meas_t m = to_run(&out);
	const dc_cmd_t c = {.mode = DC_MODE_VELOCITY, .vel_target = 1.0f};
	dc_drive_set_cmd(&d, &c);
	run_ticks(DP_POSITION_DIV * 10U, &m, &out);
	/* 10 position-loop periods at amax: ramp = 10 * amax * dt_pos */
	zassert_within(d.vel_cmd_ramp, 10.0f * DP_AMAX_JOINT * DP_TS * (float)DP_POSITION_DIV, 1e-4f);
	/* at the upper travel limit a positive velocity command is refused */
	m.enc_out_raw = (uint16_t)(0.80f / (DC_TWO_PI_F / (float)DP_OUT_ENC_COUNTS));
	dc_drive_disable(&d);
	run_ticks(1, &m, &out);
	dc_drive_enable(&d);
	run_ticks(1U + DP_ADC_CAL_SAMPLES + 1U, &m, &out);
	zassert_equal(d.state, DC_ST_RUN);
	dc_drive_set_cmd(&d, &c);
	run_ticks(DP_POSITION_DIV * 10U, &m, &out);
	zassert_within(d.vel_cmd_ramp, 0.0f, 1e-6f);
}

ZTEST(drive, test_following_error_when_rotor_stuck)
{
	dc_out_t out;
	dc_meas_t m = to_run(&out);
	const dc_cmd_t c = {.mode = DC_MODE_POSITION, .pos_target = 0.0f};
	dc_drive_set_cmd(&d, &c);
	run_ticks((uint32_t)(0.6f / DP_TS), &m, &out); /* encoder frozen: the joint never moves */
	zassert_equal(d.state, DC_ST_FAULT);
	zassert_true((d.faults & DC_F_FOLLOWING) != 0U);
	zassert_false(out.pwm_en);
}
