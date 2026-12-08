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

ZTEST(frame, test_cmd_codec)
{
	uint8_t p[MSG_CMD_SET_LEN] = {FT_CMD, OP_SET, 1};
	const float vals[4] = {0.5f, -1.0f, 2.0f, 3.0f};
	memcpy(&p[3], vals, sizeof(vals));
	msg_cmd_t c;
	zassert_true(msg_cmd_decode(p, sizeof(p), &c));
	zassert_equal(c.op, OP_SET);
	zassert_equal(c.mode, 1U);
	zassert_equal(c.pos, 0.5f);
	zassert_equal(c.tau_ff, 3.0f);
	zassert_false(msg_cmd_decode(p, sizeof(p) - 1U, &c), "short SET rejected");
	const uint8_t ping[] = {FT_CMD, OP_PING};
	zassert_true(msg_cmd_decode(ping, sizeof(ping), &c));
	const uint8_t ping_long[] = {FT_CMD, OP_PING, 0};
	zassert_false(msg_cmd_decode(ping_long, sizeof(ping_long), &c));
	const uint8_t wrong[] = {FT_SENSOR, OP_PING};
	zassert_false(msg_cmd_decode(wrong, sizeof(wrong), &c));
}

ZTEST(frame, test_tx_codecs)
{
	uint8_t p[MSG_ACTUATE_LEN];
	const msg_actuate_t a = {.tick = 0x01020304U, .pwm_en = 1U, .ccr = {1, 2, 3}, .state = 3U, .faults = 0x40U,
				 .q = 1.0f};
	zassert_equal(msg_actuate_encode(&a, p, sizeof(p)), MSG_ACTUATE_LEN);
	zassert_equal(p[0], FT_ACTUATE);
	zassert_equal(p[1], 0x04U);
	zassert_equal(p[13], 0x40U);
	zassert_equal(msg_actuate_encode(&a, p, sizeof(p) - 1U), 0U);
	uint8_t h[MSG_HELLO_LEN];
	zassert_equal(msg_hello_encode(1U, 2U, "a-very-long-version-string", h, sizeof(h)), MSG_HELLO_LEN);
	zassert_equal(h[1], 1U);
	zassert_equal(h[6 + HELLO_VERSION_LEN - 1U], (uint8_t)'s', "version truncated to 16 bytes");
	zassert_equal(msg_hello_encode(1U, 2U, "v", h, 3U), 0U);
	uint8_t k[MSG_ACK_LEN];
	zassert_equal(msg_ack_encode(OP_SET, 0U, k, sizeof(k)), MSG_ACK_LEN);
	zassert_equal(msg_ack_encode(OP_SET, 0U, k, 2U), 0U);
	uint8_t big[FRAME_MAX_PAYLOAD + 1U] = {0};
	uint8_t enc[FRAME_MAX_ENCODED + 8U];
	zassert_equal(frame_encode(big, sizeof(big), enc, sizeof(enc)), 0U, "oversize payload rejected");
}

ZTEST(frame, test_empty_and_garbage_frames)
{
	frame_rx_t rx;
	frame_rx_init(&rx);
	uint8_t out[FRAME_MAX_PAYLOAD];
	zassert_equal(frame_rx_byte(&rx, 0x00U, out, sizeof(out)), 0U);
	zassert_equal(rx.framing_errors, 0U, "back-to-back delimiters are not errors");
	(void)frame_rx_byte(&rx, 0x05U, out, sizeof(out)); /* COBS code points past the end */
	(void)frame_rx_byte(&rx, 0x00U, out, sizeof(out));
	zassert_equal(rx.framing_errors, 1U);
}
