/*
 *  vor.c - Decode the radial (bearing-from-station) of a VOR signal.
 *
 *  VOR signal structure on the AM-demodulated envelope:
 *
 *    - A 30 Hz REFERENCE tone, FM-modulated onto a 9960 Hz subcarrier
 *      with ±480 Hz deviation. Its phase is fixed relative to magnetic
 *      north.
 *    - A 30 Hz VARIABLE tone, AM-modulated directly on the carrier.
 *      The VOR antenna rotates its phase pattern so that the variable
 *      tone lags/leads the reference tone by exactly the bearing of
 *      the receiver from the station.
 *
 *  So the receiver just needs to extract both 30 Hz tones and measure
 *  the phase difference between them.
 *
 *  Signal chain:
 *
 *      envelope S ─┬─► mix 30 Hz ─► LPF ─────────────────► sig30_var
 *                  │
 *                  └─► mix 9960 Hz ─► BPF(510) ─► FM-demod ─► mix 30 Hz ─► LPF ─► sig30_ref
 *
 *      bearing = arg( sig30_ref · conj(sig30_var) )
 *
 *  (plus a small fixed offset compensating for the group-delay
 *  difference between the two paths).
 */

#include <math.h>
#include <stdio.h>
#include <complex.h>
#include "vortrack.h"

/* ---- Elliptic IIR biquads (designed for FSINT = 50 kHz) --------- */

typedef struct {
	complex double xv[8], yv[8];
} filterstate_t;

/* Bandpass around 9960 Hz with ~510 Hz bandwidth, for isolating the
   reference subcarrier before FM-demodulation. */
static complex double filter510(complex double V, filterstate_t *st)
{
	st->xv[0] = st->xv[1]; st->xv[1] = st->xv[2];
	st->xv[2] = st->xv[3]; st->xv[3] = st->xv[4];
	st->xv[4] = V;
	st->yv[0] = st->yv[1]; st->yv[1] = st->yv[2];
	st->yv[2] = st->yv[3]; st->yv[3] = st->yv[4];
	st->yv[4] =   (st->xv[0] + st->xv[4])
	            + 1.3724127962 * (st->xv[1] + st->xv[3])
	            + 0.7448255925 * st->xv[2]
	            + (-0.9133512299) * st->yv[2]
	            + ( 1.9094231878) * st->yv[3];
	return st->yv[4];
}

/* Narrow lowpass used on both the reference and variable 30 Hz paths
   after they have been mixed down to DC. Pass band well under 30 Hz. */
static complex double filterlow(complex double V, filterstate_t *st)
{
	st->xv[0] = st->xv[1]; st->xv[1] = st->xv[2];
	st->xv[2] = st->xv[3]; st->xv[3] = st->xv[4];
	st->xv[4] = V;
	st->yv[0] = st->yv[1]; st->yv[1] = st->yv[2];
	st->yv[2] = st->yv[3]; st->yv[3] = st->yv[4];
	st->yv[4] =   (st->xv[0] + st->xv[4])
	            +  0.0000142122 * st->xv[1]
	            +  0.0000142122 * st->xv[3]
	            -  1.9999715756 * st->xv[2]
	            + (-0.9972352026) * st->yv[2]
	            + ( 1.9972326511) * st->yv[3];
	return st->yv[4];
}

/* ---- Bearing decoder --------------------------------------------- */

void vor_process(float S)
{
	/* Three filter states: ref-path LPF, variable-path LPF, and the
	   9960 Hz BPF used before FM demodulation. */
	static filterstate_t flt_ref, flt_var, flt_fm;

	/* 30 Hz local oscillator; phase difference integrator. */
	static double         phase = 0;
	static double         sum = 0;      /* accumulated bearing */
	static double         prev_A;       /* previous raw bearing for unwrap */
	static double         unwrap = 0;   /* phase unwrap offset */
	static complex double prev_fm;      /* previous FM-path sample for ∆-phase */

	/* Skip the first 100 ms to let the IIR filters settle before we
	   start accumulating. */
	static int n = -FSINT / 10;

	const double W30 = 2.0 * M_PI * 30.0 / FSINT;

	/* Advance 30 Hz LO. */
	phase += W30;
	if (phase > M_PI) phase -= 2.0 * M_PI;

	/* --- Variable path: direct 30 Hz AM --------------------------- */
	complex double sig30_var = cexp(phase * -I) * S;
	sig30_var = filterlow(sig30_var, &flt_var);

	/* --- Reference path: FM-demod of 9960 Hz subcarrier ----------- */
	/* Mix the 9960 Hz subcarrier down to DC using 332x the 30 Hz LO
	   (9960/30 = 332), then BPF-around-DC to isolate the ±480 Hz FM. */
	complex double fm_car = cexp((9960 / 30) * phase * -I) * S;
	fm_car = filter510(fm_car, &flt_fm);

	/* FM-demod = per-sample change in phase of the complex subcarrier. */
	double F = carg(fm_car * conj(prev_fm));
	prev_fm = fm_car;

	/* Clamp to the expected ±480 Hz FM deviation to reject out-of-band
	   noise spikes. */
	const double F_LIMIT = 2.0 * M_PI * 510.0 / FSINT;
	if (F >  F_LIMIT) F =  F_LIMIT;
	if (F < -F_LIMIT) F = -F_LIMIT;

	/* Mix the recovered 30 Hz reference tone down to DC and LPF. */
	complex double sig30_ref = cexp(phase * -I) * F;
	sig30_ref = filterlow(sig30_ref, &flt_ref);

	/* Bearing = phase( reference × conj(variable) ), plus a fixed
	   +26 samples-worth offset to cancel the aggregate group delay
	   difference between the two paths. */
	double A = carg(sig30_ref * conj(sig30_var))
	         + 26 * 2.0 * M_PI * 30.0 / FSINT;

	if (n > 0) {
		/* Unwrap across the ±π boundary so averaging is linear. */
		if ((A - prev_A) >  M_PI) unwrap -= 2.0 * M_PI;
		if ((A - prev_A) < -M_PI) unwrap += 2.0 * M_PI;
		sum += A + unwrap;
	}
	prev_A = A;

	n++;
	if (n > interval * FSINT) {
		double avg = fmod(180.0 / M_PI * sum / n, 360.0);
		if (avg < 0) avg += 360;
		printf("%5.1f  ID:%s\n", avg, morse_ident());
		n = 0;
		sum = 0;
	}
}
