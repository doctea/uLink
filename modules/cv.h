/*
 * cv: what a CV value means, the same for every module with CV outputs or inputs.
 *
 * A value is a signed 16-bit number in steps of 1/3 mV: 3000 is 1 V, 250 is one semitone at
 * 1 V per octave, and -15000 is -5 V. It never depends on the DAC, the ADC or the range.
 * -10 V to +10 V fits, with a little left for calibration.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_MODULE_CV_H
#define ULINK_MODULE_CV_H

enum {
	ULINK_CV_VOLT = 3000,     /* also one octave */
	ULINK_CV_SEMITONE = 250
};

/* ranges. A value outside the range stops at its end. 0 is the widest: parameters start at 0, so
 * a brain that never sets a range still gets the right voltages */
enum {
	ULINK_CV_BI10 = 0,  /* -10 to +10 V */
	ULINK_CV_BI5 = 1,   /*  -5 to  +5 V */
	ULINK_CV_UNI10 = 2, /*   0 to +10 V */
	ULINK_CV_UNI5 = 3   /*   0 to  +5 V */
};

#endif
