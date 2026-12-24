/*
 * uLink — target core shared by the app node (ulink_node) and the bootloader (ulink_boot):
 * request framing, response building, SYS and ADDR services, deferred address/reset.
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_TARGET_H
#define ULINK_TARGET_H

#include "ulink.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Porting surface of a node. Everything except set_address is optional (may be NULL).
 * All calls happen from ulink_*_poll() (main loop) except irq(), which may also be
 * called from the context that posts events and from the I2C ISR.
 */
typedef struct {
	/* program the I2C slave address (7 bit) into the peripheral */
	void (*set_address)(void *ctx, uint8_t addr);
	/* drive the open-drain IRQ line: true = pull low */
	void (*irq)(void *ctx, bool asserted);
	/* free running microseconds */
	uint32_t (*micros)(void *ctx);
	/* store the assigned address (0 = forget) across resets */
	void (*persist_address)(void *ctx, uint8_t addr);
	/* reset the MCU, into the bootloader if to_bootloader */
	void (*reset)(void *ctx, bool to_bootloader);
	/* bus pin 3 changes role (ULINK_LINE_*), called from the I2C ISR. SYNC: input, rising edge
	 * interrupt at the highest priority -> ulink_node_sync(). OFF: input, no interrupt.
	 * NULL: this port has no SYNC support */
	void (*line)(void *ctx, uint8_t mode);
} ulink_target_hal_t;

enum { ULINK_RESET_NONE = 0, ULINK_RESET_APP, ULINK_RESET_BOOT };

typedef struct {
	const ulink_target_hal_t *hal;
	void *ctx;
	ulink_identity_t id;

	uint8_t addr;
	uint8_t seed;
	bool assigned;
	bool is_boot;
	bool app_valid;

	volatile uint8_t busy;
	volatile uint8_t evt_count;
	volatile uint8_t drops;
	uint8_t line;                     /* ULINK_LINE_*, set by the host */
	bool line_known;                  /* the host has set it since the start */
	uint8_t damaged;                  /* requests that arrived damaged, wraps */
	volatile bool outputs_off;
	uint8_t last_cmd;
	uint8_t last_result;

	/* deferred until the transaction is over (ulink_target_poll) */
	volatile uint8_t pending_addr;    /* 0 = none */
	volatile bool pending_persist;
	volatile uint8_t pending_reset;

	uint8_t resp[ULINK_MAX_RESP];
	uint8_t resp_len;
} ulink_target_t;

/* a parsed request */
typedef struct {
	bool gc;
	uint8_t cmd;
	uint8_t len;
	const uint8_t *p;
} ulink_req_t;

void ulink_target_init(ulink_target_t *t, const ulink_target_hal_t *hal, void *ctx,
                       const ulink_identity_t *id, uint8_t persisted_addr, bool is_boot);

/* validate framing + PEC. ULINK_OK or an error code; req->cmd is valid whenever len >= 1 */
uint8_t ulink_target_parse(ulink_target_t *t, bool gc, const uint8_t *buf, uint8_t n, ulink_req_t *req);

/* SYS + ADDR. Returns true if handled; *result set; query responses are prepared in t->resp */
bool ulink_target_handle_common(ulink_target_t *t, const ulink_req_t *req, uint8_t *result, bool *replied);

/* finish a request: record result, prepare STATUS unless a query response was prepared */
void ulink_target_finish(ulink_target_t *t, uint8_t cmd, uint8_t result, bool replied);

/* prepare a response frame */
void ulink_target_reply(ulink_target_t *t, uint8_t result, uint8_t cmd, const uint8_t *payload, uint8_t len);
void ulink_target_reply_status(ulink_target_t *t, uint8_t result, uint8_t cmd);

uint8_t ulink_target_flags(const ulink_target_t *t);

/* apply deferred address change / reset. Call from the main loop. */
void ulink_target_poll(ulink_target_t *t);

#ifdef __cplusplus
}
#endif

#endif /* ULINK_TARGET_H */
