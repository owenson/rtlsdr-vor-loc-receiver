/*
 *  test.c - Feed the VOR decoder a synthetic signal for known bearings
 *           and print what it recovers. No SDR hardware required.
 *
 *  For each test bearing we synthesise 5 seconds of the composite
 *  AM-envelope a VOR station would produce:
 *
 *    S(t) = P + 0.3·P·cos(30 Hz phase)                     // variable tone
 *             + 0.2·P·cos(FM-modulated 9960 Hz subcarrier)  // reference tone
 *
 *  and hand each sample to process_sample().
 */

#include <stdio.h>
#include <math.h>
#include "vortrack.h"

/* Globals that the normal main() in vortrack.c would define. */
int interval = 1;
int verbose  = 0;
int mode     = MODE_VOR;

/* Local copy of the dispatcher so this harness does not need to link
   against vortrack.c (which would drag in main() and the SDR glue). */
void process_sample(float S)
{
	morse_decode_sample(S);
	if (mode == MODE_LOC) loc_process(S);
	else                  vor_process(S);
}

static void gen(float rad)
{
	double phase    = 0;
	double phasefm  = 0;
	double pfmfreq  = 9960;    /* seed previous-sample FM freq */

	const double P = 0.5;

	printf("Test %f\n", 180.0 * rad / M_PI);

	for (int n = 0; n < 5 * FSINT; n++) {
		/* 30 Hz variable tone, 30% depth. */
		double S = P + 0.3 * P * cos(phase);

		/* Reference tone: 9960 Hz FM with ±480 Hz deviation at
		   30 Hz, phase-shifted by the tested bearing. */
		double fmfreq = 9960 + 480 * cos(phase + rad);

		/* Trapezoidal integration of instantaneous frequency. */
		phasefm += M_PI * (fmfreq + pfmfreq) / FSINT;
		if (phasefm >  M_PI) phasefm -= 2.0 * M_PI;
		if (phasefm < -M_PI) phasefm += 2.0 * M_PI;
		pfmfreq = fmfreq;

		S += 0.2 * P * cos(phasefm);

		process_sample(S);

		phase += 2.0 * M_PI * 30.0 / FSINT;
		if (phase > M_PI) phase -= 2.0 * M_PI;
	}
}

int main(void)
{
	for (int k = -7; k <= 8; k++)
		gen(k * M_PI / 4.0);
	return 0;
}
