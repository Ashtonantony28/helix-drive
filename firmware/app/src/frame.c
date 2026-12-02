/* HIL link framing (ADR 0004). See frame.h. Mirrored by helixdrive/framing.py. */
#include "frame.h"

#include <string.h>

#define CRC_POLY (0x1021U)
#define CRC_INIT (0xFFFFU)
#define CRC_TOPBIT (0x8000U)
#define BITS_PER_BYTE (8U)
#define COBS_MAX_RUN (0xFFU)
#define BYTE_MASK (0xFFU)

uint16_t frame_crc16(const uint8_t *data, size_t len)
{
	uint16_t crc = (uint16_t)CRC_INIT;
	for (size_t i = 0U; i < len; i++) {
		crc ^= (uint16_t)((uint16_t)data[i] << BITS_PER_BYTE);
		for (uint32_t b = 0U; b < BITS_PER_BYTE; b++) {
			if ((crc & CRC_TOPBIT) != 0U) {
				crc = (uint16_t)((uint16_t)(crc << 1U) ^ CRC_POLY);
			} else {
				crc = (uint16_t)(crc << 1U);
			}
		}
	}
	return crc;
}

size_t frame_encode(const uint8_t *payload, size_t len, uint8_t *out, size_t cap)
{
	uint8_t body[FRAME_MAX_PAYLOAD + FRAME_CRC_LEN];
	size_t n = 0U;
	if ((len > FRAME_MAX_PAYLOAD) || (cap < (len + FRAME_CRC_LEN + 2U))) {
		return 0U;
	}
	(void)memcpy(body, payload, len);
	const uint16_t crc = frame_crc16(payload, len);
	body[len] = (uint8_t)(crc & BYTE_MASK);
	body[len + 1U] = (uint8_t)(crc >> BITS_PER_BYTE);
	const size_t blen = len + FRAME_CRC_LEN;

	size_t code_idx = 0U;
	uint8_t code = 1U;
	n = 1U;
	for (size_t i = 0U; i < blen; i++) {
		if (body[i] == 0U) {
			out[code_idx] = code;
			code_idx = n;
			n++;
			code = 1U;
		} else {
			out[n] = body[i];
			n++;
			code++;
			if (code == COBS_MAX_RUN) {
				out[code_idx] = code;
				code_idx = n;
				n++;
				code = 1U;
			}
		}
	}
	out[code_idx] = code;
	out[n] = FRAME_DELIM;
	n++;
	return n;
}

void frame_rx_init(frame_rx_t *rx)
{
	(void)memset(rx, 0, sizeof(*rx));
}

static size_t cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t cap)
{
	size_t i = 0U;
	size_t n = 0U;
	while (i < len) {
		const uint8_t code = in[i];
		if ((code == 0U) || ((i + code) > (len + 1U))) {
			return 0U;
		}
		i++;
		for (uint8_t k = 1U; k < code; k++) {
			if (n >= cap) {
				return 0U;
			}
			out[n] = in[i];
			n++;
			i++;
		}
		if ((code < COBS_MAX_RUN) && (i < len)) {
			if (n >= cap) {
				return 0U;
			}
			out[n] = 0U;
			n++;
		}
	}
	return n;
}

size_t frame_rx_byte(frame_rx_t *rx, uint8_t b, uint8_t *payload, size_t cap)
{
	size_t result = 0U;
	if (b != FRAME_DELIM) {
		if (rx->n < sizeof(rx->buf)) {
			rx->buf[rx->n] = b;
			rx->n++;
		} else {
			rx->overflow = true;
		}
	} else {
		uint8_t body[FRAME_MAX_ENCODED];
		const size_t blen = (rx->overflow || (rx->n == 0U)) ? 0U : cobs_decode(rx->buf, rx->n, body, sizeof(body));
		if (blen > FRAME_CRC_LEN) {
			const size_t plen = blen - FRAME_CRC_LEN;
			const uint16_t crc = (uint16_t)body[plen] | (uint16_t)((uint16_t)body[plen + 1U] << BITS_PER_BYTE);
			if ((crc == frame_crc16(body, plen)) && (plen <= cap)) {
				(void)memcpy(payload, body, plen);
				result = plen;
			} else {
				rx->crc_errors++;
			}
		} else if (rx->n != 0U) {
			rx->framing_errors++;
		} else {
			/* empty frame: back-to-back delimiters, ignore */
		}
		rx->n = 0U;
		rx->overflow = false;
	}
	return result;
}

/* ---- little-endian codecs ---- */
static uint16_t rd_u16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << BITS_PER_BYTE));
}

static uint32_t rd_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) | ((uint32_t)p[2] << 16U) | ((uint32_t)p[3] << 24U);
}

static float rd_f32(const uint8_t *p)
{
	const uint32_t u = rd_u32(p);
	float f;
	(void)memcpy(&f, &u, sizeof(f));
	return f;
}

static void wr_u16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & BYTE_MASK);
	p[1] = (uint8_t)(v >> BITS_PER_BYTE);
}

static void wr_u32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & BYTE_MASK);
	p[1] = (uint8_t)((v >> 8U) & BYTE_MASK);
	p[2] = (uint8_t)((v >> 16U) & BYTE_MASK);
	p[3] = (uint8_t)((v >> 24U) & BYTE_MASK);
}

static void wr_f32(uint8_t *p, float f)
{
	uint32_t u;
	(void)memcpy(&u, &f, sizeof(u));
	wr_u32(p, u);
}

bool msg_sensor_decode(const uint8_t *p, size_t len, msg_sensor_t *m)
{
	if ((len != MSG_SENSOR_LEN) || (p[0] != (uint8_t)FT_SENSOR)) {
		return false;
	}
	m->tick = rd_u32(&p[1]);
	m->adc_a = (int16_t)rd_u16(&p[5]);
	m->adc_b = (int16_t)rd_u16(&p[7]);
	m->enc_raw = rd_u16(&p[9]);
	m->enc_out_raw = rd_u16(&p[11]);
	m->flags = p[13];
	m->vbus = rd_f32(&p[14]);
	m->temp_c = rd_f32(&p[18]);
	return true;
}

bool msg_cmd_decode(const uint8_t *p, size_t len, msg_cmd_t *m)
{
	if ((len < MSG_CMD_LEN) || (p[0] != (uint8_t)FT_CMD)) {
		return false;
	}
	(void)memset(m, 0, sizeof(*m));
	m->op = p[1];
	if (m->op == (uint8_t)OP_SET) {
		if (len != MSG_CMD_SET_LEN) {
			return false;
		}
		m->mode = p[2];
		m->pos = rd_f32(&p[3]);
		m->vel = rd_f32(&p[7]);
		m->tau = rd_f32(&p[11]);
		m->tau_ff = rd_f32(&p[15]);
	} else if (len != MSG_CMD_LEN) {
		return false;
	} else {
		/* simple op */
	}
	return true;
}

size_t msg_actuate_encode(const msg_actuate_t *m, uint8_t *p, size_t cap)
{
	if (cap < MSG_ACTUATE_LEN) {
		return 0U;
	}
	p[0] = (uint8_t)FT_ACTUATE;
	wr_u32(&p[1], m->tick);
	p[5] = m->pwm_en;
	wr_u16(&p[6], m->ccr[0]);
	wr_u16(&p[8], m->ccr[1]);
	wr_u16(&p[10], m->ccr[2]);
	p[12] = m->state;
	wr_u16(&p[13], m->faults);
	wr_f32(&p[15], m->q);
	wr_f32(&p[19], m->iq);
	wr_f32(&p[23], m->iq_ref);
	wr_f32(&p[27], m->p_ref);
	return MSG_ACTUATE_LEN;
}

size_t msg_hello_encode(uint8_t reset_reason, uint32_t boot_count, const char *version, uint8_t *p, size_t cap)
{
	if (cap < MSG_HELLO_LEN) {
		return 0U;
	}
	p[0] = (uint8_t)FT_HELLO;
	p[1] = reset_reason;
	wr_u32(&p[2], boot_count);
	(void)memset(&p[6], 0, HELLO_VERSION_LEN);
	size_t vlen = 0U;
	while ((vlen < HELLO_VERSION_LEN) && (version[vlen] != '\0')) {
		vlen++;
	}
	(void)memcpy(&p[6], version, vlen);
	return MSG_HELLO_LEN;
}

size_t msg_ack_encode(uint8_t op, uint8_t result, uint8_t *p, size_t cap)
{
	if (cap < MSG_ACK_LEN) {
		return 0U;
	}
	p[0] = (uint8_t)FT_ACK;
	p[1] = op;
	p[2] = result;
	return MSG_ACK_LEN;
}
