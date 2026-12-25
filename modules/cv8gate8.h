/*
 * cv8gate8: 8 CV and 8 gate outputs with one RGB LED each. Goes on the SYNC port (uMODULAR I2C-A).
 * Contract between the brain and the module's firmware, see ulink_contract_t.
 * DRAFT until the module's firmware lands: the unit of CV8GATE8_CV and the list of ranges are open.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_MODULE_CV8GATE8_H
#define ULINK_MODULE_CV8GATE8_H

#include "../src/ulink.h"

enum {
	CV8GATE8_CV = 0,            /* 0..7: signed, waits for SYNC */
	CV8GATE8_GATE = 8,          /* 8..15: one gate, at once. For live playing */
	CV8GATE8_RANGE = 16,        /* 16..23: output range of a CV */
	CV8GATE8_ALL = 32,          /* bit i = gate i, waits for SYNC. For everything the clock plays */
	CV8GATE8_FIRE = 33,         /* bit i = start gate i for its CV8GATE8_LENGTH, waits for SYNC. 0 bits do nothing */
	CV8GATE8_LENGTH = 40,       /* 40..47: length of a fired gate in ms, 0 = a 5 ms trigger */
	CV8GATE8_LED = 48,          /* 48..55 CV, 56..63 gates: RGB565, shown while its override bit is set */
	CV8GATE8_LED_OVERRIDE = 64  /* bit i = LED i shows CV8GATE8_LED instead of its output */
};

static const ulink_desc_t cv8gate8_params[] = {
	{ CV8GATE8_CV, 8, ULINK_T_S16, ULINK_P_R | ULINK_P_W | ULINK_P_SYNC, 0x8000, 0x7FFF, "cv" },
	{ CV8GATE8_GATE, 8, ULINK_T_BOOL, ULINK_P_R | ULINK_P_W, 0, 1, "gate" },
	{ CV8GATE8_RANGE, 8, ULINK_T_ENUM, ULINK_P_R | ULINK_P_W, 0, 3, "range" },
	{ CV8GATE8_ALL, 1, ULINK_T_BITS16, ULINK_P_R | ULINK_P_W | ULINK_P_SYNC, 0, 0x00FF, "all" },
	{ CV8GATE8_FIRE, 1, ULINK_T_TRIGGER, ULINK_P_W | ULINK_P_SYNC, 0, 0x00FF, "fire" },
	{ CV8GATE8_LENGTH, 8, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 0xFFFF, "length" },
	{ CV8GATE8_LED, 16, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 0xFFFF, "led" },
	{ CV8GATE8_LED_OVERRIDE, 1, ULINK_T_BITS16, ULINK_P_R | ULINK_P_W, 0, 0xFFFF, "led_ovr" }
};
static const ulink_contract_t LINK_CV8GATE8 = { 0x0001, 0x0022, cv8gate8_params, 8, CV8GATE8_ALL, CV8GATE8_GATE, 8 };

#endif
