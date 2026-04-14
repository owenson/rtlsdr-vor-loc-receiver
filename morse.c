/*
 *  morse.c - Decode the VOR/LOC morse ident from the AM envelope.
 *
 *  Both VOR and ILS localizer stations transmit a 2-4 character morse
 *  identifier by keying a 1020 Hz tone on top of the navigation
 *  modulation. This module:
 *
 *    1. Heterodynes the input envelope down from 1020 Hz to DC and
 *       lowpass-filters it, yielding an estimate of the tone amplitude.
 *    2. Tracks a slow noise floor and a decaying peak to derive an
 *       adaptive tone/silence threshold with hysteresis.
 *    3. Debounces raw threshold crossings, then classifies confirmed
 *       tone pulses as dits/dahs and silences as intra-letter or
 *       inter-letter gaps.
 *    4. Flushes the accumulated letters into `last_ident` after a long
 *       silence marks the end of an ident repetition.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <complex.h>
#include "vortrack.h"

/* -------- Morse code table (A-Z, 0-9) ----------------------------- */

static const char *morse_table[36] = {
	/* A */ ".-",   /* B */ "-...", /* C */ "-.-.", /* D */ "-..",
	/* E */ ".",    /* F */ "..-.", /* G */ "--.",  /* H */ "....",
	/* I */ "..",   /* J */ ".---", /* K */ "-.-",  /* L */ ".-..",
	/* M */ "--",   /* N */ "-.",   /* O */ "---",  /* P */ ".--.",
	/* Q */ "--.-", /* R */ ".-.",  /* S */ "...",  /* T */ "-",
	/* U */ "..-",  /* V */ "...-", /* W */ ".--",  /* X */ "-..-",
	/* Y */ "-.--", /* Z */ "--..",
	/* 0 */ "-----",/* 1 */ ".----",/* 2 */ "..---",/* 3 */ "...--",
	/* 4 */ "....-",/* 5 */ ".....",/* 6 */ "-....",/* 7 */ "--...",
	/* 8 */ "---..",/* 9 */ "----."
};

static char morse_lookup(const char *sym)
{
	for (int i = 0; i < 36; i++) {
		if (strcmp(sym, morse_table[i]) == 0)
			return (i < 26) ? ('A' + i) : ('0' + i - 26);
	}
	return '?';
}

/* -------- Decoder state -------------------------------------------- */

static char last_ident[32] = "";

const char *morse_ident(void)
{
	return last_ident;
}

/* Thresholds in samples. DEBOUNCE rejects sub-30 ms blips so a single
   noise spike cannot be mistaken for a dit (dit ≈ 125 ms at 8 WPM).
   END_OF_IDENT ≈ 1.5 s matches the gap the station leaves between
   successive repetitions of its ident. */
#define DEBOUNCE_MS     30
#define END_OF_IDENT_MS 1500

void morse_decode_sample(float S)
{
	/* Tone-detection integrators. */
	static double          tone_phase = 0;
	static complex double  tone_iq    = 0;
	static double          env        = 0;

	/* AGC trackers. */
	static double peak      = 0;
	static double floor_lvl = 0;
	static int    init_count = 0;

	/* Edge detector and debouncer. */
	static int tone_state   = 0;   /* confirmed tone/silence */
	static int raw_state    = 0;   /* raw thresholded tone state */
	static int stable_count = 0;   /* samples raw has held steady */
	static int duration     = 0;   /* samples in the current confirmed state */

	/* Symbol assembly. */
	static char symbols[8];
	static int  sym_idx  = 0;
	static char ident[32];
	static int  ident_idx = 0;

	const int DEBOUNCE     = FSINT * DEBOUNCE_MS     / 1000;
	const int END_OF_IDENT = FSINT * END_OF_IDENT_MS / 1000;
	const double W1020     = 2.0 * M_PI * 1020.0 / FSINT;

	/* --- 1. Extract 1020 Hz tone envelope ------------------------ */
	tone_phase += W1020;
	if (tone_phase > M_PI) tone_phase -= 2.0 * M_PI;

	/* Mix 1020 Hz down to DC, then 1-pole IIR LPF (~25 Hz cutoff). */
	tone_iq = 0.997 * tone_iq + 0.003 * (S * cexp(-I * tone_phase));

	/* Smooth the magnitude a bit more (~50 Hz cutoff). */
	env = 0.995 * env + 0.005 * cabs(tone_iq);

	/* --- 2. Prime and update noise-floor / peak trackers --------- */
	if (init_count < FSINT / 2) {
		/* Seed trackers with whatever we see for the first 0.5 s,
		   otherwise the asymmetric decay below takes ages to settle. */
		floor_lvl = env;
		peak = env;
		init_count++;
		return;
	}
	/* Floor: follows drops fast, rises very slowly. */
	if (env < floor_lvl) floor_lvl = 0.5 * floor_lvl + 0.5 * env;
	else                 floor_lvl = 0.99999 * floor_lvl + 0.00001 * env;

	/* Peak: follows increases instantly, decays slowly. */
	if (env > peak) peak = env;
	else            peak = 0.99998 * peak + 0.00002 * env;

	/* Without enough SNR, assume silence and do not attempt to decode. */
	if (peak < floor_lvl * 1.8) {
		tone_state = 0;
		duration++;
		return;
	}

	/* --- 3. Threshold with hysteresis and debounce --------------- */
	const double threshold = floor_lvl + 0.35 * (peak - floor_lvl);
	const double hyst      = 0.10 * (peak - floor_lvl);
	const int new_raw = raw_state
	    ? (env > threshold - hyst)
	    : (env > threshold + hyst);

	if (new_raw != raw_state) {
		raw_state = new_raw;
		stable_count = 0;
	}
	stable_count++;
	duration++;

	/* Confirm a state change only once the raw state has been stable
	   for DEBOUNCE samples. Rejects short noise spikes during
	   silences and short dropouts in the middle of a tone. */
	if (raw_state != tone_state && stable_count >= DEBOUNCE) {
		double ms = 1000.0 * (duration - DEBOUNCE) / FSINT;

		if (tone_state) {
			/* Tone ended: classify length as dit or dah.
			   Boundary ≈ 2×dit-length at typical station WPM. */
			if (sym_idx < 7)
				symbols[sym_idx++] = (ms < 200.0) ? '.' : '-';
		} else {
			/* Silence ended: if it was long enough to be a letter
			   gap (3 dit lengths), flush the accumulated symbols. */
			if (ms > 200.0 && sym_idx > 0) {
				symbols[sym_idx] = 0;
				char c = morse_lookup(symbols);
				if (ident_idx < 31) ident[ident_idx++] = c;
				sym_idx = 0;
			}
		}
		if (verbose)
			fprintf(stderr, "morse: %s %.0f ms  (env=%.4f peak=%.4f flr=%.4f)\n",
			        tone_state ? "TONE" : "GAP ", ms, env, peak, floor_lvl);

		tone_state = raw_state;
		duration = DEBOUNCE;   /* we have already been in the new state this long */
	}

	/* --- 4. End-of-ident: long silence commits the accumulated ID - */
	if (!tone_state && duration > END_OF_IDENT && (ident_idx > 0 || sym_idx > 0)) {
		/* Flush a trailing symbol if the silence arrived before a
		   letter gap was seen (final letter of the ident). */
		if (sym_idx > 0) {
			symbols[sym_idx] = 0;
			char c = morse_lookup(symbols);
			if (ident_idx < 31) ident[ident_idx++] = c;
			sym_idx = 0;
		}
		ident[ident_idx] = 0;

		/* Require at least 2 letters so a single noise-dit cannot
		   overwrite a previously-decoded valid ident. */
		if (ident_idx >= 2)
			strncpy(last_ident, ident, sizeof(last_ident) - 1);
		ident_idx = 0;
	}
}
