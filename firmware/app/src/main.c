/* Helix Drive joint firmware entry point. Architecture: docs/firmware.md; decisions: ADR 0002 and 0004. */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "app_state.h"
#include "breadcrumb.h"
#include "hil_link.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	breadcrumb_init();
	const uint8_t why = breadcrumb_last_reason();
	printk("%s boot #%u, last reset: %s (detail %u)\n", HELIX_FW_VERSION, breadcrumb_boot_count(),
	       breadcrumb_reason_str(why), breadcrumb_last_detail());

	int rc = hil_link_init();
	rc = (rc == 0) ? supervisor_start() : rc;
	rc = (rc == 0) ? ctrl_task_start() : rc;
	rc = (rc == 0) ? comms_task_start() : rc;
	if (rc != 0) {
		LOG_ERR("init failed: %d", rc);
		return rc;
	}

	uint8_t buf[MSG_HELLO_LEN];
	const size_t n = msg_hello_encode(why, breadcrumb_boot_count(), HELIX_FW_VERSION, buf, sizeof(buf));
	(void)hil_link_send(buf, n);
	LOG_INF("ready");
	return 0;
}
