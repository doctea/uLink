/*
 * uLink — expander (node) side: parameter table, event queue, bus pin 3 (IRQ or SYNC).
 *
 * Wiring it to an I2C target driver:
 *   - on every received frame (STOP or repeated START): ulink_node_on_receive()
 *   - when the host reads: send ulink_node_response(), then 0xFF for any extra byte
 *   - rising edge of pin 3 while it is SYNC: ulink_node_sync()
 *   - main loop: ulink_node_poll()
 *   - your drivers: ulink_node_post() when an input changes
 *
 * Context rules: on_receive runs in the I2C ISR. ulink_node_sync() runs in the pin 3 ISR,
 * which should have the highest priority: it may interrupt the I2C ISR, so ports that do
 * this must define ULINK_CRITICAL_BEGIN/END. ulink_node_post() must be called from one
 * context whose priority is not above the I2C ISR. Callbacks run in ISR context: keep them
 * short, or poll ulink_node_take_dirty() instead of using on_write.
 *
 * Exact outputs: load the hardware from on_stage (DAC buffers, shift registers), then only
 * fire its trigger (LDAC, RCLK) from on_sync, the first thing that runs on the edge.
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
#define ULINK_NODE_MAX_PARAMS 128 /* multiple of 8, up to 256. RAM: 4.4 bytes each */
#endif
#ifndef ULINK_NODE_QUEUE
#define ULINK_NODE_QUEUE 16 /* power of two */
#endif

#if (ULINK_NODE_QUEUE & (ULINK_NODE_QUEUE - 1)) != 0 || ULINK_NODE_QUEUE > 128
#error "ULINK_NODE_QUEUE must be a power of two <= 128"
#endif
#if (ULINK_NODE_MAX_PARAMS % 8) != 0 || ULINK_NODE_MAX_PARAMS < 8 || ULINK_NODE_MAX_PARAMS > 256
#error "ULINK_NODE_MAX_PARAMS must be a multiple of 8, 8..256"
#endif

typedef struct {
	uint8_t id;
	uint16_t value;
	uint16_t t; /* ticks of ULINK_TICK_US */
} ulink_event_t;

typedef void (*ulink_write_cb_t)(void *user, uint8_t id, uint16_t value);
typedef void (*ulink_sync_cb_t)(void *user, uint32_t tick);

typedef struct {
	ulink_target_t t;

	const ulink_desc_t *groups;
	uint8_t ngroups;

	volatile uint16_t value[ULINK_NODE_MAX_PARAMS];
	uint16_t staged[ULINK_NODE_MAX_PARAMS];
	volatile uint8_t staged_mask[ULINK_NODE_MAX_PARAMS / 8];
	volatile uint8_t dirty[ULINK_NODE_MAX_PARAMS / 8];
	uint8_t notify[ULINK_NODE_MAX_PARAMS / 8];

	ulink_event_t q[ULINK_NODE_QUEUE];
	volatile uint8_t head, tail;

	ulink_event_t inflight[ULINK_EVENT_READ_MAX];
	uint8_t inflight_n;
	uint8_t inflight_seq;
	uint8_t seq;

	/* clock: SYNC edges are uClock ticks */
	volatile uint32_t next_tick; /* number of the next edge */
	volatile uint16_t ppqn;      /* ticks per quarter note, 0 until the host sends CLOCK */
	volatile bool running;

	/* one BITS16 parameter that mirrors a run of BOOL ones */
	uint8_t mask_id, mask_first, mask_count;

	ulink_write_cb_t on_write;
	ulink_write_cb_t on_stage;
	ulink_sync_cb_t on_sync;
	void *user;
} ulink_node_t;

/*
 * contract: from modules/ (kept by pointer). ids must be < ULINK_NODE_MAX_PARAMS.
 * id: only hw_rev, fw_* and uid count, the rest is filled in.
 * persisted_addr: the address stored by persist_address() (0 if none).
 * Returns false if a group is out of range.
 */
bool ulink_node_init(ulink_node_t *n, const ulink_target_hal_t *hal, void *ctx,
                     const ulink_identity_t *id, const ulink_contract_t *contract, uint8_t persisted_addr);

/* on_write: a value went live. on_sync: a SYNC edge, before its staged values go live */
void ulink_node_set_callbacks(ulink_node_t *n, ulink_write_cb_t on_write, ulink_sync_cb_t on_sync, void *user);
/* on_stage: a value for the next edge arrived, preload the hardware with it. on_sync then fires
 * it, so with on_stage set on_write and take_dirty only report live values. May be called again before the
 * edge with another value for the same id: the last one counts. 0 for a TRIGGER: nothing to fire */
void ulink_node_on_stage(ulink_node_t *n, ulink_write_cb_t on_stage);
/* done by ulink_node_init() from the contract: mask_id (BITS16) and first_id.. (count BOOLs, <= 16) are the same outputs: a write to either
 * updates both. The callbacks and take_dirty only ever report mask_id. Only the mask can be staged */
void ulink_node_link_mask(ulink_node_t *n, uint8_t mask_id, uint8_t first_id, uint8_t count);

/* I2C target glue */
void ulink_node_on_receive(ulink_node_t *n, bool general_call, const uint8_t *buf, uint8_t len);
uint8_t ulink_node_response(ulink_node_t *n, const uint8_t **buf);
void ulink_node_poll(ulink_node_t *n);
void ulink_node_sync(ulink_node_t *n); /* pin 3 rising edge */

/* application side */
void ulink_node_post(ulink_node_t *n, uint8_t id, uint16_t value);                 /* timestamp = now */
void ulink_node_post_at(ulink_node_t *n, uint8_t id, uint16_t value, uint32_t t_us); /* timestamp captured earlier */
uint16_t ulink_node_value(const ulink_node_t *n, uint8_t id);
bool ulink_node_take_dirty(ulink_node_t *n, uint8_t *id); /* next host-written id, false if none */
void ulink_node_set_outputs_off(ulink_node_t *n, bool off); /* e.g. no rack power: shown in STATUS */
const ulink_desc_t *ulink_node_find(const ulink_node_t *n, uint8_t id);

#ifdef __cplusplus
}
#endif

#endif /* ULINK_NODE_H */
