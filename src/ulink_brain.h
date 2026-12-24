/*
 * uLink — brain: modules as parameters. Set, get, and a callback for what changes.
 *
 * Sits on one ulink_host_t per bus and does the rest: finds the modules, keeps every value,
 * sends what changed, holds clocked values for the SYNC edge, brings back a module that
 * restarted, repeats writes that arrived damaged. set and get never touch the bus.
 *
 *   ulink_brain_init, add_bus..., plug..., scan          at start, blocking
 *   ulink_brain_service(b, bus)                          often, from the one task that owns the bus
 *   ulink_brain_poll(b)                                  from the application's loop: callbacks
 *   ulink_brain_set, get, clock, tick                    from anywhere
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_BRAIN_H
#define ULINK_BRAIN_H

#include "ulink_host.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef ULINK_BRAIN_MAX_BUSES
#define ULINK_BRAIN_MAX_BUSES 4
#endif
#ifndef ULINK_BRAIN_MAX_LINKS
#define ULINK_BRAIN_MAX_LINKS 24
#endif
#ifndef ULINK_BRAIN_MAX_PARAMS
#define ULINK_BRAIN_MAX_PARAMS 128 /* parameter ids per module, a multiple of 8 */
#endif
#ifndef ULINK_BRAIN_QUEUE
#define ULINK_BRAIN_QUEUE 64 /* changes waiting for ulink_brain_poll(), <= 255 */
#endif

typedef struct {
	/* short critical section around the values, between the callers of set/get and service.
	 * enter returns a state for leave, so it can nest inside an interrupt. NULL: one thread */
	uint32_t (*enter)(void *ctx);
	void (*leave)(void *ctx, uint32_t state);
	/* optional: something is waiting for this bus, wake the task that calls service */
	void (*wake)(void *ctx, uint8_t bus);
} ulink_brain_port_t;

enum {
	ULINK_LINK_MISSING = 0, /* not plugged in, or it stopped answering */
	ULINK_LINK_READY,
	ULINK_LINK_OUTPUTS_OFF, /* works, but its outputs are disabled, e.g. no rack power */
	ULINK_LINK_MISMATCH     /* found, but its firmware doesn't offer this contract: update it */
};

/* one plugged module */
typedef struct {
	const ulink_contract_t *contract;
	uint8_t bus;
	int16_t node;          /* index in the node table of the bus, -1 = none */
	bool bound;            /* ready to use */
	bool seen;             /* was ready once: what changes while it is away is reported */
	bool mismatch;
	uint16_t value[ULINK_BRAIN_MAX_PARAMS];
	uint8_t dirty[ULINK_BRAIN_MAX_PARAMS / 8]; /* to be sent */
	uint8_t owned[ULINK_BRAIN_MAX_PARAMS / 8]; /* set by the application: sent again when needed */
} ulink_link_t;

/* a module changed a parameter */
typedef void (*ulink_param_cb_t)(void *user, uint8_t link, uint8_t param, uint16_t value);

struct ulink_brain;
typedef struct {
	struct ulink_brain *brain;
	ulink_host_t *host;
	uint8_t index;
	volatile bool clock_due;
	uint32_t t_check;
} ulink_brain_bus_t;

typedef struct ulink_brain {
	const ulink_brain_port_t *port;
	void *ctx;
	ulink_brain_bus_t bus[ULINK_BRAIN_MAX_BUSES];
	uint8_t buses;
	ulink_link_t *link[ULINK_BRAIN_MAX_LINKS];
	uint8_t links;

	/* clock of the SYNC ports. ppqn 0: ulink_brain_clock() was never called */
	volatile bool running;
	uint16_t ppqn;
	volatile uint32_t next_tick;

	struct { uint8_t link, param; uint16_t value; uint32_t t_us; } q[ULINK_BRAIN_QUEUE];
	volatile uint8_t q_head, q_tail;

	ulink_param_cb_t on_param;
	void *user;
	uint32_t event_time;   /* micros() of the change whose callback is running */
	volatile uint16_t errors; /* writes that got no answer */
	volatile uint16_t drops;  /* changes lost because poll was called too rarely */
} ulink_brain_t;

/* port may be NULL */
void ulink_brain_init(ulink_brain_t *b, const ulink_brain_port_t *port, void *ctx);
void ulink_brain_on_param(ulink_brain_t *b, ulink_param_cb_t cb, void *user);

/* h: initialized, with its line role and skip list. Returns the bus index, -1 when full */
int ulink_brain_add_bus(ulink_brain_t *b, ulink_host_t *h);
/* expect a module. l: storage, stays in use. Returns its link id: 0, 1, 2... in the order of the
 * calls, whatever is plugged in. Two modules of a type: two calls. Clocked outputs are sent in
 * this order, so plug CV modules before gate modules */
int ulink_brain_plug(ulink_brain_t *b, ulink_link_t *l, const ulink_contract_t *contract);

/* find the modules on all buses: at start, and later to find new ones. Blocks up to ~0.5 s per bus
 * while nothing else may use the buses. Returns the number of modules found, < 0 on error */
int ulink_brain_scan(ulink_brain_t *b);

/* false: no such parameter, read only or out of range. true for a missing module too: it gets the
 * value when it appears (not a TRIGGER: false). While the clock runs, parameters with the SYNC flag
 * wait for the next edge: set at tick N what plays at tick N + 1 */
bool ulink_brain_set(ulink_brain_t *b, uint8_t link, uint8_t param, uint16_t value);
/* the last value known: set here, or reported by the module. 0 if there is none */
uint16_t ulink_brain_get(ulink_brain_t *b, uint8_t link, uint8_t param);
uint8_t ulink_brain_state(const ulink_brain_t *b, uint8_t link); /* ULINK_LINK_* */

/* SYNC ports: the clock starts, stops or jumps. next_tick: number of the next edge */
void ulink_brain_clock(ulink_brain_t *b, bool running, uint16_t ppqn, uint32_t next_tick);
/* on every tick, so that a module that restarts gets its position back */
static inline void ulink_brain_tick(ulink_brain_t *b, uint32_t tick) { b->next_tick = tick + 1; }

/* new firmware for one module (.ulf file), also for one in ULINK_LINK_MISMATCH. Takes seconds,
 * while nothing else may use its bus. 0 on success, else ULINK_E_* or a result code */
int ulink_brain_flash(ulink_brain_t *b, uint8_t link, const uint8_t header[ULINK_HEADER_LEN],
                      ulink_image_read_t read, void *src, ulink_progress_cb_t progress, void *user);

/* send what waits, read what changed. One caller at a time per bus. When it returns, everything set
 * before the call has been sent, or will be repeated by the next call */
void ulink_brain_service(ulink_brain_t *b, uint8_t bus);
/* run the callback for the oldest change. false: nothing left */
bool ulink_brain_poll(ulink_brain_t *b);

#ifdef __cplusplus
}
#endif

#endif /* ULINK_BRAIN_H */
