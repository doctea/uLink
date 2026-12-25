/*
 * gate16: 16 gate outputs with one RGB LED each. Goes on the SYNC port (uMODULAR I2C-A).
 * Contract between the brain and the module's firmware, see ulink_contract_t.
 * DRAFT until the module's firmware lands.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_MODULE_GATE16_H
#define ULINK_MODULE_GATE16_H

#include "../src/ulink.h"

enum {
	GATE16_GATE = 0,          /* 0..15: one gate, at once. For live playing */
	GATE16_LENGTH = 16,       /* 16..31: length of a fired gate in ms, 0 = a 5 ms trigger */
	GATE16_ALL = 32,          /* bit i = gate i, waits for SYNC. For everything the clock plays */
	GATE16_FIRE = 33,         /* bit i = start gate i for its GATE16_LENGTH, waits for SYNC. 0 bits do nothing */
	GATE16_LED = 48,          /* 48..63: RGB565, shown while its override bit is set */
	GATE16_LED_OVERRIDE = 64  /* bit i = LED i shows GATE16_LED instead of its gate */
};

static const ulink_desc_t gate16_params[] = {
	{ GATE16_GATE, 16, ULINK_T_BOOL, ULINK_P_R | ULINK_P_W, 0, 1, "gate" },
	{ GATE16_LENGTH, 16, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 0xFFFF, "length" },
	{ GATE16_ALL, 1, ULINK_T_BITS16, ULINK_P_R | ULINK_P_W | ULINK_P_SYNC, 0, 0xFFFF, "all" },
	{ GATE16_FIRE, 1, ULINK_T_TRIGGER, ULINK_P_W | ULINK_P_SYNC, 0, 0xFFFF, "fire" },
	{ GATE16_LED, 16, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 0xFFFF, "led" },
	{ GATE16_LED_OVERRIDE, 1, ULINK_T_BITS16, ULINK_P_R | ULINK_P_W, 0, 0xFFFF, "led_ovr" }
};
static const ulink_contract_t LINK_GATE16 = { 0x0001, 0x0020, gate16_params, 6, GATE16_ALL, GATE16_GATE, 16 };

#endif
