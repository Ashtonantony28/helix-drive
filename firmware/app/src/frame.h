/* HIL link framing and payload codecs (ADR 0004). Portable C11: also built into the host ztest suite.
 * Frame = COBS(payload || crc16_le(payload)) || 0x00. CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). */
#ifndef HELIX_FRAME_H
#define HELIX_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FRAME_MAX_PAYLOAD (48U)
#define FRAME_CRC_LEN (2U)
#define FRAME_MAX_ENCODED (FRAME_MAX_PAYLOAD + FRAME_CRC_LEN + 2U)
#define FRAME_DELIM (0x00U)

enum frame_type {
	FT_SENSOR = 0x01,
	FT_CMD = 0x02,
	FT_ACTUATE = 0x81,
	FT_HELLO = 0x82,
	FT_ACK = 0x83,
};

enum cmd_op {
	OP_ENABLE = 1,
	OP_DISABLE = 2,
	OP_CLEAR = 3,
	OP_SET = 4,
	OP_INJECT_HANG = 5,
	OP_PING = 6,
	OP_INJECT_COMMS_FAULT = 7,
	OP_REPORT = 8,
};

typedef struct {
	uint32_t tick;
	int16_t adc_a;
	int16_t adc_b;
	uint16_t enc_raw;
	uint16_t enc_out_raw;
	uint8_t flags; /* bit 0: encoder valid */
	float vbus;
	float temp_c;
} msg_sensor_t;

typedef struct {
	uint8_t op;
	uint8_t mode;
	float pos;
	float vel;
	float tau;
	float tau_ff;
} msg_cmd_t;

typedef struct {
	uint32_t tick;
	uint8_t pwm_en;
	uint16_t ccr[3];
	uint8_t state;
	uint16_t faults;
	float q;
	float iq;
	float iq_ref;
	float p_ref;
} msg_actuate_t;

#define MSG_SENSOR_LEN (22U)
#define MSG_CMD_LEN (2U)
#define MSG_CMD_SET_LEN (19U)
#define MSG_ACTUATE_LEN (31U)
#define MSG_HELLO_LEN (22U)
#define MSG_ACK_LEN (3U)
#define HELLO_VERSION_LEN (16U)

uint16_t frame_crc16(const uint8_t *data, size_t len);
/* Encodes payload into out (capacity cap). Returns encoded length including the delimiter, 0 on error. */
size_t frame_encode(const uint8_t *payload, size_t len, uint8_t *out, size_t cap);

typedef struct {
	uint8_t buf[FRAME_MAX_ENCODED];
	size_t n;
	bool overflow;
	uint32_t crc_errors;
	uint32_t framing_errors;
} frame_rx_t;

void frame_rx_init(frame_rx_t *rx);
/* Feed one byte. Returns the payload length (> 0) when a valid frame completed into payload, else 0. */
size_t frame_rx_byte(frame_rx_t *rx, uint8_t b, uint8_t *payload, size_t cap);

/* Codecs (little-endian, no packed structs). decode returns false on a length/type mismatch. */
bool msg_sensor_decode(const uint8_t *p, size_t len, msg_sensor_t *m);
bool msg_cmd_decode(const uint8_t *p, size_t len, msg_cmd_t *m);
size_t msg_actuate_encode(const msg_actuate_t *m, uint8_t *p, size_t cap);
size_t msg_hello_encode(uint8_t reset_reason, uint32_t boot_count, const char *version, uint8_t *p, size_t cap);
size_t msg_ack_encode(uint8_t op, uint8_t result, uint8_t *p, size_t cap);

#endif /* HELIX_FRAME_H */
