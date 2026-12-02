/* Reset-cause breadcrumb in .noinit RAM: survives a warm reset, so the next boot can report why the last
 * one ended (task watchdog, fatal error, requested) and count boots. */
#ifndef HELIX_BREADCRUMB_H
#define HELIX_BREADCRUMB_H

#include <stdint.h>

enum reset_reason {
	RR_POWER_ON = 0,
	RR_TASK_WDT = 1,
	RR_UNEXPECTED = 2, /* RAM said "running": hardware watchdog, lockup or brown-out */
	RR_FATAL = 3,
	RR_REQUESTED = 4,
};

void breadcrumb_init(void);
uint8_t breadcrumb_last_reason(void);
uint32_t breadcrumb_last_detail(void);
uint32_t breadcrumb_boot_count(void);
/* Record why we are about to reset (called right before sys_reboot). */
void breadcrumb_set(uint8_t reason, uint32_t detail);
const char *breadcrumb_reason_str(uint8_t reason);

#endif /* HELIX_BREADCRUMB_H */
