/* HIL link framing tests: CRC catalogue value, COBS round trip, corruption and overflow handling. */
#include <string.h>
#include <zephyr/ztest.h>

#include "frame.h"

ZTEST_SUITE(frame, NULL, NULL, NULL, NULL, NULL);

static size_t feed(frame_rx_t *rx, const uint8_t *enc, size_t n, uint8_t *payload)
{
	size_t got = 0U;
	for (size_t i = 0; i < n; i++) {
		const size_t r = frame_rx_byte(rx, enc[i], payload, FRAME_MAX_PAYLOAD);
		if (r > 0U) {
			got = r;
		}
	}
	return got;
}

ZTEST(frame, test_crc16_check_value)
{
	const uint8_t msg[] = "123456789";
	zassert_equal(frame_crc16(msg, 9), 0x29B1);
}

ZTEST(frame, test_roundtrip_with_zeros)
{
	uint8_t payload[FRAME_MAX_PAYLOAD];
	for (size_t i = 0; i < sizeof(payload); i++) {
		payload[i] = (uint8_t)(((i % 3U) == 0U) ? 0U : i);
	}
	uint8_t enc[FRAME_MAX_ENCODED];
	const size_t n = frame_encode(payload, sizeof(payload), enc, sizeof(enc));
	zassert_true(n > 0U);
	for (size_t i = 0; i + 1U < n; i++) {
		zassert_not_equal(enc[i], 0U);
	}
	frame_rx_t rx;
	frame_rx_init(&rx);
	uint8_t out[FRAME_MAX_PAYLOAD];
	zassert_equal(feed(&rx, enc, n, out), sizeof(payload));
	zassert_mem_equal(out, payload, sizeof(payload));
}

ZTEST(frame, test_corruption_rejected)
{
	const uint8_t payload[] = {FT_CMD, OP_PING};
	uint8_t enc[FRAME_MAX_ENCODED];
	const size_t n = frame_encode(payload, sizeof(payload), enc, sizeof(enc));
	enc[1] ^= 0x04U;
	frame_rx_t rx;
	frame_rx_init(&rx);
	uint8_t out[FRAME_MAX_PAYLOAD];
	zassert_equal(feed(&rx, enc, n, out), 0U);
	zassert_equal(rx.crc_errors + rx.framing_errors, 1U);
}

ZTEST(frame, test_overflow_resyncs)
{
	frame_rx_t rx;
	frame_rx_init(&rx);
	uint8_t out[FRAME_MAX_PAYLOAD];
	for (int i = 0; i < 200; i++) {
		(void)frame_rx_byte(&rx, 0x55U, out, sizeof(out));
	}
	(void)frame_rx_byte(&rx, 0x00U, out, sizeof(out));
	const uint8_t payload[] = {FT_CMD, OP_ENABLE};
	uint8_t enc[FRAME_MAX_ENCODED];
	const size_t n = frame_encode(payload, sizeof(payload), enc, sizeof(enc));
	zassert_equal(feed(&rx, enc, n, out), 2U, "decoder must resync after an overlong frame");
}

ZTEST(frame, test_sensor_codec)
{
	uint8_t p[MSG_SENSOR_LEN] = {FT_SENSOR, 7, 0, 0, 0, 0x02, 0x08, 0xF8, 0x07, 0x39, 0x30, 0x00, 0x30, 1};
	const float vbus = 48.0f;
	const float temp = 25.5f;
	memcpy(&p[14], &vbus, 4);
	memcpy(&p[18], &temp, 4);
	msg_sensor_t m;
	zassert_true(msg_sensor_decode(p, sizeof(p), &m));
	zassert_equal(m.tick, 7U);
	zassert_equal(m.adc_a, 2050);
	zassert_equal(m.adc_b, 2040);
	zassert_equal(m.enc_raw, 12345U);
	zassert_equal(m.enc_out_raw, 12288U);
	zassert_equal(m.vbus, 48.0f);
	zassert_false(msg_sensor_decode(p, sizeof(p) - 1U, &m));
}
