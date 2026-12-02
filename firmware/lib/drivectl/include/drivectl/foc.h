/* Field-oriented control transforms (ADR 0001: amplitude-invariant Clarke, d axis on the rotor flux). */
#ifndef DRIVECTL_FOC_H
#define DRIVECTL_FOC_H

typedef struct {
	float a;
	float b;
} dc_ab_t;

typedef struct {
	float d;
	float q;
} dc_dq_t;

/* Clarke from two measured phases, assuming ia + ib + ic = 0. */
dc_ab_t dc_clarke(float ia, float ib);
dc_dq_t dc_park(dc_ab_t x, float s, float c);
dc_ab_t dc_inv_park(dc_dq_t x, float s, float c);
/* Min-max (third-harmonic equivalent) SVPWM. duty[] in [0, 1]; linear up to |v| = vbus/sqrt(3). */
void dc_svpwm(dc_ab_t v, float vbus, float duty[3]);
/* Circular voltage limit with d-axis priority. Returns 1 if the vector was limited. */
int dc_limit_dq(dc_dq_t *v, float vmax);

#endif /* DRIVECTL_FOC_H */
