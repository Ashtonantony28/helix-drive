/* Shared application state: the drive instance, its lock and link statistics. */
#ifndef HELIX_APP_STATE_H
#define HELIX_APP_STATE_H

#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include "drivectl/drive.h"

#define HELIX_FW_VERSION "helix-drive 0.1"

/* Lock around every access to the drive object (control step, command handling, shell). */
k_spinlock_key_t drive_lock(void);
void drive_unlock(k_spinlock_key_t key);
dc_drive_t *drive_get(void);

/* k_uptime of the last host command (any op): the supervisor's comms-timeout reference. */
extern atomic_t g_last_cmd_ms;
/* Set by the fault-injection command (CONFIG_HELIX_FAULT_INJECTION) to stall the control thread. */
extern atomic_t g_inject_hang;

typedef struct {
	uint32_t steps;
	uint32_t overruns;   /* sensor frames dropped because the control thread was behind */
	uint32_t cyc_min;
	uint32_t cyc_max;
	uint64_t cyc_sum;
} ctrl_stats_t;

void ctrl_stats_get(ctrl_stats_t *out);

int ctrl_task_start(void);
int comms_task_start(void);
int supervisor_start(void);

#endif /* HELIX_APP_STATE_H */
