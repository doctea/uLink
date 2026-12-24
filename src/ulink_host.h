/*
 * uLink — host (brain) side: enumeration, parameters, events, clock, firmware update.
 * One ulink_host_t per physical bus. Blocking calls; every bus access goes through
 * hal->xfer, which must have a finite timeout.
 *
 * On a SYNC port (h->line = ULINK_LINE_SYNC before ulink_host_enumerate()):
 *   - the clock raises pin 3 on every tick, before any other work of that tick
 *   - right after tick N the bus task sends ulink_host_stage() with the values of tick N + 1,
 *     CV before gates, and only then calls ulink_host_service_one()
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_HOST_H
#define ULINK_HOST_H

#include "ulink.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	/* write wn bytes, then (repeated START) read rn bytes; either may be 0.
	 * 0 on success, negative on NACK/timeout/bus error. */
	int (*xfer)(void *ctx, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn);
	uint32_t (*micros)(void *ctx);
	void (*delay_ms)(void *ctx, uint32_t ms);
	/* optional: true while the shared IRQ line is low. NULL = polled bus */
	bool (*irq_asserted)(void *ctx);
} ulink_host_hal_t;

typedef struct {
	bool present;
	uint8_t addr;
	uint8_t ack_seq;
	uint8_t errors;    /* saturating count of failed transactions */
	uint8_t fails;     /* failed ulink_host_check() in a row, 0 = it answers */
	uint8_t damaged_seen;
	uint8_t line;      /* role of pin 3 this node accepted (ULINK_LINE_*) */
	uint8_t flags;     /* STATUS flags at the last ulink_host_check() */
	bool restarted;    /* set by ulink_host_check(), cleared by the user: it lost all its values */
	bool damaged;      /* same: it received damaged requests, a write may be missing */
	bool retry;        /* the last event read failed: IRQ may be high with a batch pending */
	bool more;         /* the last event read came back full */
	bool needs_clock;  /* on SYNC and (re)started: send ulink_host_clock() */
	uint32_t t_poll;   /* last event read, us */
	ulink_identity_t id;
} ulink_host_node_t;

typedef void (*ulink_event_cb_t)(void *user, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us);
typedef void (*ulink_progress_cb_t)(void *user, uint32_t done, uint32_t total);

typedef struct {
	const ulink_host_hal_t *hal;
	void *ctx;
	ulink_host_node_t *nodes;
	uint8_t max_nodes;

	uint8_t retries;     /* extra attempts on PEC/bus error (default 2) */
	uint8_t event_batch; /* events per EVENT_READ (default 4, max ULINK_EVENT_READ_MAX) */
	uint8_t irq_rounds;  /* max passes over the nodes while IRQ stays low (default 4) */
	uint8_t line;        /* what pin 3 is on this port. Default: IRQ with hal->irq_asserted, else OFF */
	uint32_t poll_us;    /* ports without IRQ: read each input module this often (default 2000) */
	const uint8_t *skip; /* addresses of other chips on this bus, never touched */
	uint8_t nskip;
	uint8_t next, check_next;

	ulink_event_cb_t on_event;
	void *user;

	/* last response, valid after a successful query */
	uint8_t resp[ULINK_MAX_RESP];
	uint8_t resp_len; /* payload length */
} ulink_host_t;

/* nodes: caller-owned table; node indexes are stable across ulink_host_enumerate() */
void ulink_host_init(ulink_host_t *h, const ulink_host_hal_t *hal, void *ctx,
                     ulink_host_node_t *nodes, uint8_t max_nodes);
void ulink_host_on_event(ulink_host_t *h, ulink_event_cb_t cb, void *user);
/* addresses the host must leave alone, <= ULINK_EVICT_MAX (kept by pointer). Before enumerate */
void ulink_host_skip(ulink_host_t *h, const uint8_t *addrs, uint8_t n);

/* low level: >= 0 node result code (payload in h->resp + 3, h->resp_len bytes), < 0 ULINK_E_* */
int ulink_host_query(ulink_host_t *h, uint8_t addr, uint8_t cmd, const uint8_t *p, uint8_t len, uint8_t expect_max);
/* write only, no response read. 0 or ULINK_E_BUS */
int ulink_host_send(ulink_host_t *h, uint8_t addr, uint8_t cmd, const uint8_t *p, uint8_t len);
const uint8_t *ulink_host_payload(const ulink_host_t *h);

/* discovery: returns number of present nodes, or < 0 */
int ulink_host_enumerate(ulink_host_t *h);
int ulink_host_identify(ulink_host_t *h, uint8_t addr, ulink_identity_t *id);
int ulink_host_find_uid(ulink_host_t *h, const uint8_t uid[ULINK_UID_LEN], uint8_t *addr);

/* parameters (node = index in the node table) */
int ulink_host_desc(ulink_host_t *h, uint8_t node, uint8_t group, ulink_desc_t *d);
int ulink_host_get(ulink_host_t *h, uint8_t node, uint8_t id, uint16_t *values, uint8_t count);
int ulink_host_set(ulink_host_t *h, uint8_t node, uint8_t id, const uint16_t *values, uint8_t count);         /* fire and forget */
int ulink_host_set_checked(ulink_host_t *h, uint8_t node, uint8_t id, const uint16_t *values, uint8_t count); /* reads the outcome */
/* like set, for scattered ids: bit i of mask = a value for id + i follows, in order (<= 16) */
int ulink_host_set_mask(ulink_host_t *h, uint8_t node, uint8_t id, uint16_t mask, const uint16_t *values);
/* same, but applied on the next SYNC edge. On a node without SYNC it is applied on arrival */
int ulink_host_stage(ulink_host_t *h, uint8_t node, uint8_t id, uint16_t mask, const uint16_t *values);
/* tell every SYNC node the transport state and the tick number of the next edge.
 * Send it on start, stop, continue, and whenever the tick number jumps */
int ulink_host_clock(ulink_host_t *h, bool running, uint16_t ppqn, uint32_t next_tick);
/* same for one module, e.g. one that restarted: what waits on the others is kept */
int ulink_host_clock_node(ulink_host_t *h, uint8_t node, bool running, uint16_t ppqn, uint32_t next_tick);
int ulink_host_notify(ulink_host_t *h, uint8_t node, uint8_t id, uint8_t count, bool on);
/* status[ULINK_STATUS_LEN] */
int ulink_host_status(ulink_host_t *h, uint8_t node, uint8_t *status);

/* events: read one node (returns events dispatched or < 0) */
int ulink_host_read_events(ulink_host_t *h, uint8_t node);
/* at most one read, of the next module that may have something. Returns events dispatched,
 * 0 if there was nothing to do. Call it between outputs: an output never waits for more than
 * one transfer. Output-only modules are never read */
int ulink_host_service_one(ulink_host_t *h);
/* repeat until nothing is pending (bounded) */
int ulink_host_service(ulink_host_t *h);
/* background, about every 100 ms: asks the next node for its STATUS and updates its flags, fails,
 * restarted and damaged. A module that restarted gets the role of pin 3 again.
 * Returns the node index (look at nodes[i].fails), or ULINK_E_STATE without modules */
int ulink_host_check(ulink_host_t *h);

/* firmware update. read() fills len bytes of the image at off, returns 0 on success */
typedef int (*ulink_image_read_t)(void *src, uint32_t off, uint8_t *buf, uint32_t len);
int ulink_host_flash(ulink_host_t *h, uint8_t node, const uint8_t header[ULINK_HEADER_LEN],
                     ulink_image_read_t read, void *src, ulink_progress_cb_t progress, void *user);

#ifdef __cplusplus
}
#endif

#endif /* ULINK_HOST_H */
