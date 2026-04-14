/*
 *  rtl-sdr-vor-loc-receiver - VOR / ILS localizer receiver
 *
 *  Public interface shared by all translation units.
 */

#ifndef VORTRACK_H
#define VORTRACK_H

/* Sample rate of the AM-demodulated baseband stream fed to the decoders.
   All IIR coefficients and phase accumulators are tuned to this rate,
   so changing it requires re-designing the filters. */
#define FSINT 50000

/* Operating mode, selected automatically from the tuned frequency. */
#define MODE_VOR 0
#define MODE_LOC 1

/* Globals owned by vortrack.c, read by the decoder and SDR front-ends. */
extern int freq;
extern int mode;
extern int verbose;
extern int interval;

/* Called by the SDR front-end (rtl.c / airspy.c) once per decimated
   AM sample. Dispatches to the morse ident decoder plus either the
   VOR bearing decoder or the localizer DDM decoder. */
void process_sample(float S);

/* Decoders (implemented in vor.c, loc.c, morse.c). */
void morse_decode_sample(float S);
const char *morse_ident(void);

void vor_process(float S);
void loc_process(float S);

#endif
