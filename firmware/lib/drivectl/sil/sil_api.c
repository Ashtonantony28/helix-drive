/* Flat C API over dc_drive_t for host SIL via Python ctypes (helixdrive/sil.py). Not built for targets. */
#include <stddef.h>
#include <stdlib.h>

#include "drivectl/drive.h"

dc_drive_t *sil_new(void)
{
	dc_drive_t *d = (dc_drive_t *)malloc(sizeof(dc_drive_t));
	if (d != NULL) {
		dc_drive_init(d);
	}
	return d;
}

void sil_free(dc_drive_t *d)
{
	free(d);
}

/* meas: adc_a, adc_b, enc_raw, enc_out_raw, enc_valid; fmeas: vbus, temp. out: pwm_en, duty[3].
 * telem: the 14 dc_telem_t fields in declaration order, then state, then faults (helixdrive/sil.py). */
void sil_step(dc_drive_t *d, const int32_t imeas[5], const float fmeas[2], float out[4], float telem[16])
{
	dc_meas_t m;
	m.adc_a = (int16_t)imeas[0];
	m.adc_b = (int16_t)imeas[1];
	m.enc_raw = (uint16_t)imeas[2];
	m.enc_out_raw = (uint16_t)imeas[3];
	m.enc_valid = (imeas[4] != 0);
	m.vbus = fmeas[0];
	m.temp_c = fmeas[1];
	dc_out_t o;
	dc_drive_step(d, &m, &o);
	out[0] = o.pwm_en ? 1.0f : 0.0f;
	out[1] = o.duty[0];
	out[2] = o.duty[1];
	out[3] = o.duty[2];
	const dc_telem_t *t = &d->t;
	const float v[] = {t->ia, t->ib, t->id, t->iq, t->vd, t->vq, t->id_ref, t->iq_ref, t->vel_ref,
			   t->q, t->qd, t->p_ref, t->theta_e, t->iq_limit};
	for (size_t i = 0; i < (sizeof(v) / sizeof(v[0])); i++) {
		telem[i] = v[i];
	}
	telem[14] = (float)d->state;
	telem[15] = (float)d->faults;
}

void sil_enable(dc_drive_t *d, int en)
{
	if (en != 0) {
		dc_drive_enable(d);
	} else {
		dc_drive_disable(d);
	}
}

int sil_clear(dc_drive_t *d)
{
	return dc_drive_clear_faults(d) ? 1 : 0;
}

void sil_cmd(dc_drive_t *d, int mode, float pos, float vel, float tau, float tau_ff)
{
	dc_cmd_t c;
	c.mode = (dc_mode_t)mode;
	c.pos_target = pos;
	c.vel_target = vel;
	c.tau_target = tau;
	c.tau_ff = tau_ff;
	dc_drive_set_cmd(d, &c);
}

void sil_raise(dc_drive_t *d, unsigned fault)
{
	dc_drive_raise_fault(d, fault);
}
