/* Command thread: host commands (enable / disable / clear / set-point / ping / test injections). On the joint
 * board these arrive over CAN-FD from the hub; the handling is identical. */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/task_wdt/task_wdt.h>

#include "app_state.h"
#include "drivectl/drive_params.h"
#include "hil_link.h"

LOG_MODULE_REGISTER(comms, LOG_LEVEL_INF);

#define COMMS_STACK_SIZE (2048)
#define COMMS_POLL_MS (50)
#define ACK_OK (0U)
#define ACK_REJECTED (1U)
#define WDT_COMMS_FACTOR (2U)

K_THREAD_STACK_DEFINE(comms_stack, COMMS_STACK_SIZE);
static struct k_thread comms_thread;
atomic_t g_last_cmd_ms;

extern void helix_task_wdt_cb(int channel_id, void *user_data);

/* Control-step timing in hardware-timer cycles and ns. Under QEMU -icount shift=0, 1 ns == 1 instruction. */
static void report_timing(void)
{
	ctrl_stats_t s;
	ctrl_stats_get(&s);
	const uint32_t hz = (uint32_t)sys_clock_hw_cycles_per_sec();
	const uint32_t mean = (s.steps > 0U) ? (uint32_t)(s.cyc_sum / s.steps) : 0U;
	printk("TIMING steps=%u overruns=%u hz=%u cyc_min=%u cyc_max=%u cyc_mean=%u ns_max=%u ns_mean=%u\n",
	       s.steps, s.overruns, hz, s.cyc_min, s.cyc_max, mean,
	       (uint32_t)(((uint64_t)s.cyc_max * 1000000000ULL) / hz),
	       (uint32_t)(((uint64_t)mean * 1000000000ULL) / hz));
}

static uint8_t handle(const msg_cmd_t *c)
{
	uint8_t result = ACK_OK;
	dc_drive_t *d = drive_get();
	k_spinlock_key_t key = drive_lock();
	switch (c->op) {
	case OP_ENABLE:
		dc_drive_enable(d);
		break;
	case OP_DISABLE:
		dc_drive_disable(d);
		break;
	case OP_CLEAR:
		(void)dc_drive_clear_faults(d);
		break;
	case OP_SET:
		if (c->mode <= (uint8_t)DC_MODE_TORQUE) {
			const dc_cmd_t cmd = {
				.mode = (dc_mode_t)c->mode,
				.pos_target = c->pos,
				.vel_target = c->vel,
				.tau_target = c->tau,
				.tau_ff = c->tau_ff,
			};
			dc_drive_set_cmd(d, &cmd);
		} else {
			result = ACK_REJECTED;
		}
		break;
	case OP_PING:
		break;
	case OP_REPORT:
		report_timing();
		break;
	case OP_INJECT_HANG:
		if (IS_ENABLED(CONFIG_HELIX_FAULT_INJECTION)) {
			(void)atomic_set(&g_inject_hang, 1);
		} else {
			result = ACK_REJECTED;
		}
		break;
	case OP_INJECT_COMMS_FAULT:
		if (IS_ENABLED(CONFIG_HELIX_FAULT_INJECTION)) {
			dc_drive_raise_fault(d, DC_F_COMMS);
		} else {
			result = ACK_REJECTED;
		}
		break;
	default:
		result = ACK_REJECTED;
		break;
	}
	drive_unlock(key);
	return result;
}

static void comms_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	const int wdt = task_wdt_add(DP_TASK_WDT_MS * WDT_COMMS_FACTOR, helix_task_wdt_cb, (void *)"comms");
	for (;;) {
		msg_cmd_t c;
		const int rc = k_msgq_get(&g_cmd_q, &c, K_MSEC(COMMS_POLL_MS));
		(void)task_wdt_feed(wdt);
		if (rc == 0) {
			(void)atomic_set(&g_last_cmd_ms, (atomic_val_t)k_uptime_get_32());
			const uint8_t result = handle(&c);
			uint8_t buf[MSG_ACK_LEN];
			const size_t n = msg_ack_encode(c.op, result, buf, sizeof(buf));
			(void)hil_link_send(buf, n);
			if (c.op != (uint8_t)OP_PING) {
				LOG_INF("cmd op=%u result=%u", c.op, result);
			}
		}
	}
}

int comms_task_start(void)
{
	(void)atomic_set(&g_last_cmd_ms, (atomic_val_t)k_uptime_get_32());
	k_tid_t tid = k_thread_create(&comms_thread, comms_stack, K_THREAD_STACK_SIZEOF(comms_stack), comms_entry,
				      NULL, NULL, NULL, CONFIG_HELIX_COMMS_PRIORITY, 0, K_NO_WAIT);
	(void)k_thread_name_set(tid, "comms");
	return 0;
}
