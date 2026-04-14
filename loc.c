/*
 *  loc.c - Decode an ILS localizer signal.
 *
 *  A localizer radiates two overlapping lobes on the same carrier:
 *
 *    - Left  lobe (as seen from final approach) AM-modulated at 90 Hz
 *    - Right lobe                               AM-modulated at 150 Hz
 *
 *  Each tone is modulated at ~20 % depth when you are on the beam, so
 *  on the runway centerline the depths are equal. Off-centerline, the
 *  tone of the lobe you are standing in gets louder and the other one
 *  gets quieter. The standard quantity used to express this is
 *
 *      DDM = m150 - m90
 *
 *  where m90 and m150 are the AM modulation depths of the two tones.
 *  Per ICAO Annex 10, full-scale CDI deflection (2.5° from course)
 *  corresponds to |DDM| = 0.155.
 *
 *  Sign convention used here (matches most cockpit CDIs):
 *      DDM > 0  (150 Hz dominates) -> aircraft is right of course, fly left
 *      DDM < 0  (90 Hz  dominates) -> aircraft is left  of course, fly right
 */

#include <math.h>
#include <stdio.h>
#include <complex.h>
#include "vortrack.h"

/* Full-scale DDM per ICAO Annex 10 Vol. I. */
#define LOC_FULL_SCALE_DDM 0.155

/* Dead-zone half-width on DDM for the text "ON" indicator. */
#define LOC_ON_COURSE_DDM  0.002

void loc_process(float S)
{
	/* Single-pole lowpass integrators for the two heterodyned tones
	   and the DC / unmodulated carrier level. */
	static complex double iq90  = 0;
	static complex double iq150 = 0;
	static double         dc    = 0;

	/* Local oscillator phases. */
	static double phase90  = 0;
	static double phase150 = 0;

	/* Running averages over the reporting interval. */
	static double sum_m90  = 0;
	static double sum_m150 = 0;

	/* Skip the first 100 ms so the IIRs settle before averaging. */
	static int n = -FSINT / 10;

	const double W90  = 2.0 * M_PI * 90.0  / FSINT;
	const double W150 = 2.0 * M_PI * 150.0 / FSINT;

	/* Advance both LOs. */
	phase90  += W90;   if (phase90  > M_PI) phase90  -= 2.0 * M_PI;
	phase150 += W150;  if (phase150 > M_PI) phase150 -= 2.0 * M_PI;

	/* Track the DC (unmodulated carrier) level. Very narrow LPF
	   because for localizer we only care about the mean level. */
	dc = 0.9999 * dc + 0.0001 * S;

	/* Heterodyne each tone down to DC and follow with a single-pole
	   IIR LPF of ~8 Hz bandwidth. That is narrow enough to strongly
	   reject the other tone (90 vs 150 Hz) and the 1020 Hz ident. */
	iq90  = 0.999 * iq90  + 0.001 * (S * cexp(-I * phase90));
	iq150 = 0.999 * iq150 + 0.001 * (S * cexp(-I * phase150));

	if (n > 0) {
		/* For a real AM signal  S(t) = DC·(1 + m·cos(2πft))  the
		   output of a mix-and-LPF at +f has magnitude m·DC/2, so
		   m = 2·|iq| / DC. */
		double m90  = (dc > 1e-9) ? 2.0 * cabs(iq90)  / dc : 0;
		double m150 = (dc > 1e-9) ? 2.0 * cabs(iq150) / dc : 0;
		sum_m90  += m90;
		sum_m150 += m150;
	}

	n++;
	if (n > interval * FSINT) {
		double m90  = sum_m90  / n;
		double m150 = sum_m150 / n;
		double ddm  = m150 - m90;
		double dev  = ddm / LOC_FULL_SCALE_DDM;      /* ±1.0 = full scale */

		const char *side;
		if (fabs(ddm) < LOC_ON_COURSE_DDM) side = "ON";
		else if (ddm > 0)                  side = "FLY L";
		else                               side = "FLY R";

		printf("DDM:%+0.3f  dev:%+0.2f fs  m90:%0.3f m150:%0.3f  %s  ID:%s\n",
		       ddm, dev, m90, m150, side, morse_ident());

		n = 0;
		sum_m90 = 0;
		sum_m150 = 0;
	}
}
