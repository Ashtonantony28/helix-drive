/* `drive` shell commands on the console UART: status, enable, disable, clear, move, boot. */
#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "app_state.h"
#include "breadcrumb.h"
#include "hil_link.h"

static const char *const state_names[] = {"IDLE", "CAL_ADC", "ALIGN", "RUN", "FAULT"};

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	dc_drive_t *d = drive_get();
	k_spinlock_key_t key = drive_lock();
	const dc_state_t st = d->state;
	const uint32_t faults = d->faults;
	const dc_telem_t t = d->t;
	drive_unlock(key);
	ctrl_stats_t s;
	ctrl_stats_get(&s);
	shell_print(sh, "state %s faults 0x%02x q %.4f rad qd %.3f rad/s iq %.2f/%.2f A", state_names[st], faults,
		    (double)t.q, (double)t.qd, (double)t.iq, (double)t.iq_ref);
	if (s.steps > 0U) {
		shell_print(sh, "steps %u overruns %u step cycles min %u max %u mean %u", s.steps, s.overruns,
			    s.cyc_min, s.cyc_max, (uint32_t)(s.cyc_sum / s.steps));
	}
	shell_print(sh, "link rx errors %u", hil_link_rx_errors());
	return 0;
}

static int cmd_enable(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	k_spinlock_key_t key = drive_lock();
	dc_drive_enable(drive_get());
	drive_unlock(key);
	return 0;
}

static int cmd_disable(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	k_spinlock_key_t key = drive_lock();
	dc_drive_disable(drive_get());
	drive_unlock(key);
	return 0;
}

static int cmd_clear(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	k_spinlock_key_t key = drive_lock();
	const bool left = dc_drive_clear_faults(drive_get());
	drive_unlock(key);
	shell_print(sh, "%s", left ? "faults cleared" : "no latched fault state");
	return 0;
}

static int cmd_move(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	const float q = strtof(argv[1], NULL);
	const dc_cmd_t c = {.mode = DC_MODE_POSITION, .pos_target = q};
	k_spinlock_key_t key = drive_lock();
	dc_drive_set_cmd(drive_get(), &c);
	drive_unlock(key);
	shell_print(sh, "target %.4f rad", (double)q);
	return 0;
}

static int cmd_boot(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "boot #%u, last reset: %s (detail %u)", breadcrumb_boot_count(),
		    breadcrumb_reason_str(breadcrumb_last_reason()), breadcrumb_last_detail());
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_drive,
	SHELL_CMD(status, NULL, "Drive state, faults, telemetry and step timing", cmd_status),
	SHELL_CMD(enable, NULL, "Enable (ADC cal, align, home, hold)", cmd_enable),
	SHELL_CMD(disable, NULL, "Disable (bridge off)", cmd_disable),
	SHELL_CMD(clear, NULL, "Clear latched faults", cmd_clear),
	SHELL_CMD_ARG(move, NULL, "move <joint rad>", cmd_move, 2, 0),
	SHELL_CMD(boot, NULL, "Boot count and last reset cause", cmd_boot),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(drive, &sub_drive, "Helix joint drive", NULL);
