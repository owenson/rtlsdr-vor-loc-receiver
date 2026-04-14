/*
 *  rtl-sdr-vor-loc-receiver - VOR / ILS localizer receiver
 *  Copyright (c) 2017 Thierry Leconte (f4dwv)
 *
 *  This file wires everything together:
 *    - parses command-line options
 *    - validates the tuned frequency and picks VOR vs localizer mode
 *    - installs signal handlers
 *    - hands control to the appropriate SDR front-end, which drives
 *      process_sample() for every AM-demodulated sample
 */

#include <stdlib.h>
#include <stdio.h>
#include <unistd.h>
#include <signal.h>
#include <getopt.h>
#include <math.h>
#include <complex.h>

#include "vortrack.h"

/* -------- Globals shared across modules --------------------------- */

int verbose  = 0;
int interval = 2;
int freq;
int mode     = MODE_VOR;

/* -------- SDR front-end glue -------------------------------------- */
/* Only one of WITH_RTL / WITH_AIRSPY is defined at compile time. */

#if (WITH_RTL)
int initRtl(int dev_index, int fr);
int runRtlSample(void);
int devid = 0;
int ppm   = 0;
int gain  = 1000;
#endif

#ifdef WITH_AIRSPY
int init_airspy(int freq);
int runAirspy(void);
int gain = 18;
#endif

/* -------- Sample dispatcher --------------------------------------- */

/* Single entry point called by the SDR front-end for every
   AM-demodulated sample. The morse ident decoder always runs (both
   VOR and localizer transmit the ident), and the navigation decoder
   is chosen by `mode`. */
void process_sample(float S)
{
	morse_decode_sample(S);
	if (mode == MODE_LOC)
		loc_process(S);
	else
		vor_process(S);
}

/* -------- Command-line handling ----------------------------------- */

static void sighandler(int signum)
{
	(void)signum;
	exit(0);
}

static void usage(void)
{
	fprintf(stderr,
		"rtl-sdr-vor-loc-receiver - VOR / ILS localizer receiver\n"
		"Copyright (c) 2018 Thierry Leconte\n\n");
#if WITH_AIRSPY
	fprintf(stderr, "Usage: rtl-sdr-vor-loc-receiver [-g gain] [-l interval] frequency_MHz\n");
	fprintf(stderr, " -g gain      : linearity gain [0-21] (default 18)\n");
#endif
#if WITH_RTL
	fprintf(stderr, "Usage: rtl-sdr-vor-loc-receiver [-g gain] [-l interval] [-p ppm] [-r device] frequency_MHz\n");
	fprintf(stderr, " -g gain      : tuner gain in tenths of dB (e.g. 500 = 50 dB)\n");
	fprintf(stderr, " -p ppm       : frequency correction in ppm\n");
	fprintf(stderr, " -r n         : rtl-sdr device index\n");
#endif
	fprintf(stderr, " -l interval  : seconds between measurements\n");
	fprintf(stderr, " -v           : verbose logging\n");
	exit(1);
}

/* Detect mode from frequency.

   ILS localizers occupy 108.10 - 111.95 MHz on the ODD first-decimal
   frequencies only (e.g. 108.10, 108.15, 108.30, 108.35, ...). Even
   first-decimal frequencies in the same range, and everything above
   112 MHz up to 118 MHz, are VOR. */
static int mode_from_frequency(int freq_hz)
{
	if (freq_hz >= 112000000)
		return MODE_VOR;

	int tenths_mhz = (freq_hz / 100000) % 10;
	return (tenths_mhz & 1) ? MODE_LOC : MODE_VOR;
}

int main(int argc, char **argv)
{
	int c;
	struct sigaction sigact;

	while ((c = getopt(argc, argv, "vg:l:p:r:h")) != EOF) {
		switch ((char)c) {
		case 'v': verbose  = 1;             break;
		case 'l': interval = atoi(optarg);  break;
		case 'g': gain     = atoi(optarg);  break;
#ifdef WITH_RTL
		case 'p': ppm      = atoi(optarg);  break;
		case 'r': devid    = atoi(optarg);  break;
#endif
		case 'h':
		default:
			usage();
		}
	}

	if (optind >= argc) {
		fprintf(stderr, "need frequency\n");
		exit(-2);
	}
	freq = (int)(atof(argv[optind]) * 1000000.0);

	if (freq < 108000000 || freq > 118000000) {
		fprintf(stderr, "invalid frequency (must be 108-118 MHz)\n");
		exit(-2);
	}

	mode = mode_from_frequency(freq);
	if (verbose)
		fprintf(stderr, "mode: %s\n", mode == MODE_LOC ? "LOC" : "VOR");

	/* Clean shutdown on common termination signals so the SDR has a
	   chance to release USB handles if the front-end cares. */
	sigact.sa_handler = sighandler;
	sigemptyset(&sigact.sa_mask);
	sigact.sa_flags = 0;
	sigaction(SIGINT,  &sigact, NULL);
	sigaction(SIGTERM, &sigact, NULL);
	sigaction(SIGQUIT, &sigact, NULL);

#if (WITH_RTL)
	if (initRtl(devid, freq))
		exit(-1);
	runRtlSample();
#endif
#ifdef WITH_AIRSPY
	if (init_airspy(freq))
		exit(-1);
	runAirspy();
#endif

	return 0;
}
