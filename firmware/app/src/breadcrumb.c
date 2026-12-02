#include "breadcrumb.h"

#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>

#define BC_MAGIC (0x48445256U) /* "HDRV" */
#define BC_RUNNING (0xFFU)

struct breadcrumb {
	uint32_t magic;
	uint32_t reason;
	uint32_t detail;
	uint32_t boot_count;
	uint32_t check; /* ~magic ^ boot_count: rejects random RAM contents at power-on */
};

static __noinit struct breadcrumb bc;
static uint8_t last_reason;
static uint32_t last_detail;

void breadcrumb_init(void)
{
	const bool valid = (bc.magic == BC_MAGIC) && (bc.check == (~BC_MAGIC ^ bc.boot_count));
	if (!valid) {
		last_reason = (uint8_t)RR_POWER_ON;
		last_detail = 0U;
		bc.boot_count = 0U;
	} else if (bc.reason == BC_RUNNING) {
		last_reason = (uint8_t)RR_UNEXPECTED;
		last_detail = 0U;
	} else {
		last_reason = (uint8_t)bc.reason;
		last_detail = bc.detail;
	}
	bc.magic = BC_MAGIC;
	bc.boot_count++;
	bc.check = ~BC_MAGIC ^ bc.boot_count;
	bc.reason = BC_RUNNING;
	bc.detail = 0U;
}

uint8_t breadcrumb_last_reason(void)
{
	return last_reason;
}

uint32_t breadcrumb_last_detail(void)
{
	return last_detail;
}

uint32_t breadcrumb_boot_count(void)
{
	return bc.boot_count;
}

void breadcrumb_set(uint8_t reason, uint32_t detail)
{
	bc.reason = reason;
	bc.detail = detail;
}

const char *breadcrumb_reason_str(uint8_t reason)
{
	static const char *const names[] = {"power-on", "task-watchdog", "unexpected", "fatal-error", "requested"};
	return (reason < ARRAY_SIZE(names)) ? names[reason] : "?";
}
