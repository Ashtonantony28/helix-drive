/* Motor encoder tracking: exact multi-turn count accumulation plus a PLL velocity observer. */
#ifndef DRIVECTL_ENCODER_H
#define DRIVECTL_ENCODER_H

#include <stdint.h>

typedef struct {
	int32_t counts;      /* multi-turn motor position, encoder counts (exact) */
	uint16_t last_raw;
	int32_t last_step;   /* signed counts moved on the last update */
	float pll_res;       /* PLL estimate minus measured position, counts (kept small: float32-safe) */
	float w_est;         /* PLL velocity, motor rad/s */
	int primed;
} dc_enc_t;

void dc_enc_init(dc_enc_t *e);
/* Feed one raw sample; returns the signed step in counts (wrap-corrected). */
int32_t dc_enc_update(dc_enc_t *e, uint16_t raw);

#endif /* DRIVECTL_ENCODER_H */
