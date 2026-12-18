/*
 * uLink — expander (node) side: parameter table, event queue, IRQ, SYNC.
 *
 * Wiring it to an I2C target driver:
 *   - on every received frame (STOP or repeated START): ulink_node_on_receive()
 *   - when the host reads: send ulink_node_response(), then 0xFF for any extra byte
 *   - main loop: ulink_node_poll()
 *   - your drivers: ulink_node_post() when an input changes
 *
 * Context rules: on_receive runs in the I2C ISR. ulink_node_post() must be called from
 * one context whose priority is not above the I2C ISR. on_write callbacks run inside
 * on_receive (ISR context): keep them short, or poll ulink_node_take_dirty() instead.
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_NODE_H
#define ULINK_NODE_H

#include "ulink_target.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef ULINK_NODE_MAX_PARAMS
#define ULINK_NODE_MAX_PARAMS 64
#endif
#ifndef ULINK_NODE_QUEUE
#define ULINK_NODE_QUEUE 16 /* power of two */
#endif

#if (ULINK_NODE_QUEUE & (ULINK_NODE_QUEUE - 1)) != 0 || ULINK_NODE_QUEUE > 128
#error "ULINK_NODE_QUEUE must be a power of two <= 128"
#endif

typedef struct {
	uint8_t id;
	uint16_t value;
	uint16_t t; /* ticks of ULINK_TICK_US */
} ulink_event_t;

typedef void (*ulink_write_cb_t)(void *user, uint8_t id, uint16_t value);
typedef void (*ulink_sync_cb_t)(void *user, uint8_t cmd, const uint8_t *payload, uint8_t len);

typedef struct {
	ulink_target_t t;

	const ulink_desc_t *groups;
	uint8_t ngroups;

	volatile uint16_t value[ULINK_NODE_MAX_PARAMS];
	uint16_t staged[ULINK_NODE_MAX_PARAMS];
	uint8_t staged_mask[ULINK_NODE_MAX_PARAMS / 8];
	volatile uint8_t dirty[ULINK_NODE_MAX_PARAMS / 8];
	uint8_t notify[ULINK_NODE_MAX_PARAMS / 8];

	ulink_event_t q[ULINK_NODE_QUEUE];
	volatile uint8_t head, tail;

	ulink_event_t inflight[ULINK_EVENT_READ_MAX];
	uint8_t inflight_n;
	uint8_t inflight_seq;
	uint8_t seq;

	ulink_write_cb_t on_write;
	ulink_sync_cb_t on_sync;
	void *user;
} ulink_node_t;

/*
 * groups: descriptor table (kept by pointer, must outlive the node).
 * ids must be < ULINK_NODE_MAX_PARAMS. id->groups/caps are filled in.
 * persisted_addr: the address stored by persist_address() (0 if none).
 * Returns false if a group is out of range.
 */
bool ulink_node_init(ulink_node_t *n, const ulink_target_hal_t *hal, void *ctx,
                     const ulink_identity_t *id, const ulink_desc_t *groups, uint8_t ngroups,
                     uint8_t persisted_addr);

void ulink_node_set_callbacks(ulink_node_t *n, ulink_write_cb_t on_write, ulink_sync_cb_t on_sync, void *user);

/* I2C target glue */
void ulink_node_on_receive(ulink_node_t *n, bool general_call, const uint8_t *buf, uint8_t len);
uint8_t ulink_node_response(ulink_node_t *n, const uint8_t **buf);
void ulink_node_poll(ulink_node_t *n);

/* application side */
void ulink_node_post(ulink_node_t *n, uint8_t id, uint16_t value);                 /* timestamp = now */
void ulink_node_post_at(ulink_node_t *n, uint8_t id, uint16_t value, uint32_t t_us); /* timestamp captured earlier */
uint16_t ulink_node_value(const ulink_node_t *n, uint8_t id);
bool ulink_node_take_dirty(ulink_node_t *n, uint8_t *id); /* next host-written id, false if none */
const ulink_desc_t *ulink_node_find(const ulink_node_t *n, uint8_t id);

#ifdef __cplusplus
}
#endif

#endif /* ULINK_NODE_H */
