/* Supervisor: task watchdog with hardware fallback, host-comms timeout, fatal-error policy. */
#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/fatal.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/task_wdt/task_wdt.h>

#if defined(CONFIG_HELIX_IMAGE_CONFIRM)
#include <zephyr/dfu/mcuboot.h>
#endif

#include "app_state.h"
#include "breadcrumb.h"
#include "drivectl/drive_params.h"

LOG_MODULE_REGISTER(supervisor, LOG_LEVEL_INF);

#define SUP_STACK_SIZE (1536)
#define SUP_PERIOD_MS (50)
#define WDT_SUP_FACTOR (4U)

K_THREAD_STACK_DEFINE(sup_stack, SUP_STACK_SIZE);
static struct k_thread sup_thread;

/* Task watchdog expiry (ISR context): leave a breadcrumb and reset. If this handler itself cannot run, the
 * hardware watchdog fallback (CONFIG_TASK_WDT_HW_FALLBACK_DELAY) resets the MCU instead. */
void helix_task_wdt_cb(int channel_id, void *user_data)
{
	const char *name = (const char *)user_data;
	printk("TASK WDT: channel %d (%s) starved, resetting\n", channel_id, (name != NULL) ? name : "?");
	breadcrumb_set((uint8_t)RR_TASK_WDT, (uint32_t)channel_id);
	sys_reboot(SYS_REBOOT_WARM);
}

/* Fatal errors (faults, stack overflow, asserts): never halt a motor drive with the bridge in an unknown
 * state; record and reset (the bridge is off at reset by the gate-driver enable pull-down). */
void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	ARG_UNUSED(esf);
	LOG_PANIC();
	printk("FATAL: reason %u, resetting\n", reason);
	breadcrumb_set((uint8_t)RR_FATAL, (uint32_t)reason);
	sys_reboot(SYS_REBOOT_WARM);
	CODE_UNREACHABLE;
}

static bool drive_active(const dc_drive_t *d)
{
	return (d->state == DC_ST_ALIGN) || (d->state == DC_ST_RUN) || (d->state == DC_ST_CAL_ADC);
}

/* OTA safety net: confirm a test image only after it has run healthy for a while (ADR 0005). */
static void maybe_confirm_image(uint32_t now, uint32_t faults)
{
#if defined(CONFIG_HELIX_IMAGE_CONFIRM)
	static bool done;
	if (!done && (now > (uint32_t)CONFIG_HELIX_IMAGE_CONFIRM_MS) && ((faults & DC_F_INTERNAL) == 0U)) {
		if (!boot_is_img_confirmed()) {
			const int rc = boot_write_img_confirmed();
			LOG_INF("MCUboot image confirmed (rc %d)", rc);
		}
		done = true;
	}
#else
	ARG_UNUSED(now);
	ARG_UNUSED(faults);
#endif
}

static void sup_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	const int wdt = task_wdt_add(DP_TASK_WDT_MS * WDT_SUP_FACTOR, helix_task_wdt_cb, (void *)"supervisor");
	for (;;) {
		k_msleep(SUP_PERIOD_MS);
		(void)task_wdt_feed(wdt);
		const uint32_t now = k_uptime_get_32();
		const uint32_t last = (uint32_t)atomic_get(&g_last_cmd_ms);
		dc_drive_t *d = drive_get();
		k_spinlock_key_t key = drive_lock();
		const bool timeout = drive_active(d) && ((now - last) > DP_COMMS_TIMEOUT_MS);
		if (timeout && ((d->faults & DC_F_COMMS) == 0U)) {
			dc_drive_raise_fault(d, DC_F_COMMS);
		}
		const uint32_t faults = d->faults;
		drive_unlock(key);
		maybe_confirm_image(now, faults);
		if (timeout) {
			LOG_WRN("host comms timeout (%u ms): COMMS fault, torque off", now - last);
		}
	}
}

int supervisor_start(void)
{
	const struct device *hw_wdt = DEVICE_DT_GET_OR_NULL(DT_ALIAS(watchdog0));
	if ((hw_wdt != NULL) && !device_is_ready(hw_wdt)) {
		hw_wdt = NULL;
	}
	const int rc = task_wdt_init(hw_wdt);
	if (rc != 0) {
		LOG_ERR("task_wdt_init: %d", rc);
		return rc;
	}
	LOG_INF("task watchdog up (hw fallback: %s)", (hw_wdt != NULL) ? hw_wdt->name : "none");
	k_tid_t tid = k_thread_create(&sup_thread, sup_stack, K_THREAD_STACK_SIZEOF(sup_stack), sup_entry, NULL,
				      NULL, NULL, CONFIG_HELIX_SUPERVISOR_PRIORITY, 0, K_NO_WAIT);
	(void)k_thread_name_set(tid, "supervisor");
	return 0;
}
