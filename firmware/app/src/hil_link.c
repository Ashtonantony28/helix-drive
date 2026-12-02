#include "hil_link.h"

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(hil_link, LOG_LEVEL_INF);

#define HIL_UART_NODE DT_CHOSEN(helix_hil_uart)
#define SENSOR_Q_DEPTH (4)
#define CMD_Q_DEPTH (8)
#define RX_CHUNK (16)

K_MSGQ_DEFINE(g_sensor_q, sizeof(msg_sensor_t), SENSOR_Q_DEPTH, 4);
K_MSGQ_DEFINE(g_cmd_q, sizeof(msg_cmd_t), CMD_Q_DEPTH, 4);
static K_MUTEX_DEFINE(tx_lock);

static const struct device *const uart = DEVICE_DT_GET(HIL_UART_NODE);
static frame_rx_t rx;
static atomic_t sensor_drops;

static void dispatch(const uint8_t *p, size_t len)
{
	if (p[0] == (uint8_t)FT_SENSOR) {
		msg_sensor_t s;
		if (msg_sensor_decode(p, len, &s)) {
			if (k_msgq_put(&g_sensor_q, &s, K_NO_WAIT) != 0) {
				/* control thread behind: keep the newest sample, count the overrun */
				msg_sensor_t old;
				(void)k_msgq_get(&g_sensor_q, &old, K_NO_WAIT);
				(void)k_msgq_put(&g_sensor_q, &s, K_NO_WAIT);
				(void)atomic_inc(&sensor_drops);
			}
		}
	} else if (p[0] == (uint8_t)FT_CMD) {
		msg_cmd_t c;
		if (msg_cmd_decode(p, len, &c)) {
			(void)k_msgq_put(&g_cmd_q, &c, K_NO_WAIT);
		}
	} else {
		/* unknown frame types are ignored (forward compatibility) */
	}
}

static void uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);
	uint8_t chunk[RX_CHUNK];
	uint8_t payload[FRAME_MAX_PAYLOAD];
	while ((uart_irq_update(dev) > 0) && (uart_irq_rx_ready(dev) > 0)) {
		const int n = uart_fifo_read(dev, chunk, sizeof(chunk));
		for (int i = 0; i < n; i++) {
			const size_t plen = frame_rx_byte(&rx, chunk[i], payload, sizeof(payload));
			if (plen > 0U) {
				dispatch(payload, plen);
			}
		}
	}
}

int hil_link_init(void)
{
	if (!device_is_ready(uart)) {
		LOG_ERR("HIL UART not ready");
		return -ENODEV;
	}
	frame_rx_init(&rx);
	int rc = uart_irq_callback_user_data_set(uart, uart_isr, NULL);
	if (rc == 0) {
		uart_irq_rx_enable(uart);
	}
	return rc;
}

int hil_link_send(const uint8_t *payload, size_t len)
{
	uint8_t enc[FRAME_MAX_ENCODED];
	const size_t n = frame_encode(payload, len, enc, sizeof(enc));
	if (n == 0U) {
		return -EINVAL;
	}
	(void)k_mutex_lock(&tx_lock, K_FOREVER);
	for (size_t i = 0U; i < n; i++) {
		uart_poll_out(uart, enc[i]);
	}
	(void)k_mutex_unlock(&tx_lock);
	return 0;
}

uint32_t hil_link_rx_errors(void)
{
	return rx.crc_errors + rx.framing_errors;
}

uint32_t hil_link_sensor_drops(void)
{
	return (uint32_t)atomic_get(&sensor_drops);
}
