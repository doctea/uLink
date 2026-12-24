/*
 * track_strip: 24 buttons and 24 LEDs. Goes on the IRQ port (uMODULAR I2C-B).
 * Contract between the brain and the module's firmware, see ulink_contract_t.
 * DRAFT until the module's firmware lands.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_MODULE_TRACK_STRIP_H
#define ULINK_MODULE_TRACK_STRIP_H

#include "../src/ulink.h"

enum {
	STRIP_BUTTON = 0, /* 0..23: 1 while pressed */
	STRIP_LED = 32    /* 32..55: brightness 0..255 */
};
#define STRIP_COUNT 24

static const ulink_desc_t track_strip_params[] = {
	{ STRIP_BUTTON, STRIP_COUNT, ULINK_T_BOOL, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1, "button" },
	{ STRIP_LED, STRIP_COUNT, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 255, "led" }
};
static const ulink_contract_t LINK_TRACK_STRIP = { 0x0001, 0x0010, track_strip_params, 2, 0, 0, 0 };

#endif
