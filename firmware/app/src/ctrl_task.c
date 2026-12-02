/* Control thread: one dc_drive_step per sensor sample (the ADC-complete event on the real board), then the
 * PWM compare values go out. Cooperative priority: nothing preempts a step except ISRs. */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/task_wdt/task_wdt.h>

#include "app_state.h"
#include "drivectl/drive_params.h"
#include "hil_link.h"
#include "pwm_hal.h"

LOG_MODULE_REGISTER(ctrl, LOG_LEVEL_INF);

#define CTRL_STACK_SIZE (2048)
#define CTRL_IDLE_POLL_MS (20)

K_THREAD_STACK_DEFINE(ctrl_stack, CTRL_STACK_SIZE);
static struct k_thread ctrl_thread;
static struct k_spinlock lock;
static dc_drive_t drive;
static ctrl_stats_t stats = {.cyc_min = UINT32_MAX};
static struct k_spinlock stats_lock;
atomic_t g_inject_hang;

k_spinlock_key_t drive_lock(void)
{
	return k_spin_lock(&lock);
}

void drive_unlock(k_spinlock_key_t key)
{
	k_spin_unlock(&lock, key);
}

dc_drive_t *drive_get(void)
{
	return &drive;
}

void ctrl_stats_get(ctrl_stats_t *out)
{
	k_spinlock_key_t k = k_spin_lock(&stats_lock);
	*out = stats;
	out->overruns = hil_link_sensor_drops();
	k_spin_unlock(&stats_lock, k);
}

extern void helix_task_wdt_cb(int channel_id, void *user_data);

static void step_once(const msg_sensor_t *s)
{
	dc_meas_t m = {
		.adc_a = s->adc_a,
		.adc_b = s->adc_b,
		.enc_raw = s->enc_raw,
		.enc_out_raw = s->enc_out_raw,
		.enc_valid = (s->flags & 1U) != 0U,
		.vbus = s->vbus,
		.temp_c = s->temp_c,
	};
	dc_out_t out;
	msg_actuate_t a;

	const uint32_t c0 = k_cycle_get_32();
	k_spinlock_key_t key = drive_lock();
	dc_drive_step(&drive, &m, &out);
	a.state = (uint8_t)drive.state;
	a.faults = (uint16_t)drive.faults;
	a.q = drive.t.q;
	a.iq = drive.t.iq;
	a.iq_ref = drive.t.iq_ref;
	a.p_ref = drive.t.p_ref;
	drive_unlock(key);
	const uint32_t cyc = k_cycle_get_32() - c0;

	pwm_hal_apply(&out, a.ccr);
	a.tick = s->tick;
	a.pwm_en = out.pwm_en ? 1U : 0U;
	uint8_t buf[MSG_ACTUATE_LEN];
	const size_t n = msg_actuate_encode(&a, buf, sizeof(buf));
	(void)hil_link_send(buf, n);

	if (IS_ENABLED(CONFIG_HELIX_TIMING)) {
		k_spinlock_key_t k = k_spin_lock(&stats_lock);
		stats.steps++;
		stats.cyc_sum += cyc;
		stats.cyc_min = MIN(stats.cyc_min, cyc);
		stats.cyc_max = MAX(stats.cyc_max, cyc);
		k_spin_unlock(&stats_lock, k);
	}
}

static void ctrl_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	const int wdt = task_wdt_add(DP_TASK_WDT_MS, helix_task_wdt_cb, (void *)"ctrl");
	if (wdt < 0) {
		LOG_ERR("task_wdt_add failed: %d", wdt);
	}
	for (;;) {
		msg_sensor_t s;
		const int rc = k_msgq_get(&g_sensor_q, &s, K_MSEC(CTRL_IDLE_POLL_MS));
		(void)task_wdt_feed(wdt);
		if (IS_ENABLED(CONFIG_HELIX_FAULT_INJECTION) && (atomic_get(&g_inject_hang) != 0)) {
			LOG_WRN("fault injection: control thread stalls (expect task watchdog)");
			for (;;) {
				/* deliberately stuck: the task watchdog must reset the MCU */
			}
		}
		if (rc == 0) {
			step_once(&s);
		}
	}
}

int ctrl_task_start(void)
{
	dc_drive_init(&drive);
	k_tid_t tid = k_thread_create(&ctrl_thread, ctrl_stack, K_THREAD_STACK_SIZEOF(ctrl_stack), ctrl_entry, NULL,
				      NULL, NULL, K_PRIO_COOP(-(CONFIG_HELIX_CTRL_PRIORITY)), 0, K_NO_WAIT);
	(void)k_thread_name_set(tid, "ctrl");
	return 0;
}
