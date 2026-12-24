/*
 * cv16: 16 CV outputs with one RGB LED each. Goes on the SYNC port (uMODULAR I2C-A).
 * Contract between the brain and the module's firmware, see ulink_contract_t.
 * DRAFT until the module's firmware lands: the unit of CV16_OUT and the list of ranges are open.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_MODULE_CV16_H
#define ULINK_MODULE_CV16_H

#include "../src/ulink.h"

enum {
	CV16_OUT = 0,           /* 0..15: signed, waits for SYNC */
	CV16_RANGE = 16,        /* 16..31: output range */
	CV16_SLEW = 32,         /* 32..47: slew time in ms */
	CV16_LED = 48,          /* 48..63: RGB565, shown while its override bit is set */
	CV16_LED_OVERRIDE = 64  /* bit i = LED i shows CV16_LED instead of its output */
};

static const ulink_desc_t cv16_params[] = {
	{ CV16_OUT, 16, ULINK_T_S16, ULINK_P_R | ULINK_P_W | ULINK_P_SYNC, 0x8000, 0x7FFF, "cv" },
	{ CV16_RANGE, 16, ULINK_T_ENUM, ULINK_P_R | ULINK_P_W, 0, 3, "range" },
	{ CV16_SLEW, 16, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 0xFFFF, "slew" },
	{ CV16_LED, 16, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 0xFFFF, "led" },
	{ CV16_LED_OVERRIDE, 1, ULINK_T_BITS16, ULINK_P_R | ULINK_P_W, 0, 0xFFFF, "led_ovr" }
};
static const ulink_contract_t LINK_CV16 = { 0x0001, 0x0021, cv16_params, 5, 0, 0, 0 };

#endif
