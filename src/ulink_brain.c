/*
 * uLink — brain: modules as parameters (see ulink_brain.h)
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "ulink_brain.h"
#include <string.h>

#define BIT_GET(m, i) (((m)[(i) >> 3] >> ((i) & 7)) & 1)
#define BIT_SET(m, i) ((m)[(i) >> 3] |= (uint8_t)(1 << ((i) & 7)))
#define BIT_CLR(m, i) ((m)[(i) >> 3] &= (uint8_t)~(1 << ((i) & 7)))

#define CHECK_US   100000UL
#define MAX_FAILS  3 /* then only the background check still talks to the module */
#define READS_PER_CALL 32

static uint32_t enter(ulink_brain_t *b) { return b->port && b->port->enter ? b->port->enter(b->ctx) : 0; }
static void leave(ulink_brain_t *b, uint32_t s) { if (b->port && b->port->leave) b->port->leave(b->ctx, s); }
static void wake(ulink_brain_t *b, uint8_t bus) { if (b->port && b->port->wake) b->port->wake(b->ctx, bus); }

static const ulink_desc_t *find(const ulink_link_t *l, unsigned id)
{
	return ulink_desc_find(l->contract->params, l->contract->nparams, id);
}

static ulink_host_node_t *node_of(const ulink_brain_t *b, const ulink_link_t *l)
{
	return l->node < 0 ? NULL : &b->bus[l->bus].host->nodes[l->node];
}

/* ---- events from the modules ---- */

/* inside the critical section */
static void push(ulink_brain_t *b, uint8_t link, uint8_t param, uint16_t value, uint32_t t_us)
{
	uint8_t next = (uint8_t)((b->q_head + 1) % ULINK_BRAIN_QUEUE);
	if (next == b->q_tail) {
		b->drops++;
		return;
	}
	b->q[b->q_head].link = link;
	b->q[b->q_head].param = param;
	b->q[b->q_head].value = value;
	b->q[b->q_head].t_us = t_us;
	b->q_head = next;
}

static void on_event(void *user, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us)
{
	ulink_brain_bus_t *bus = (ulink_brain_bus_t *)user;
	ulink_brain_t *b = bus->brain;
	for (uint8_t i = 0; i < b->links; i++) {
		ulink_link_t *l = b->link[i];
		if (l->bus != bus->index || l->node != node || !l->bound || !find(l, id))
			continue;
		uint32_t s = enter(b);
		if (!BIT_GET(l->dirty, id)) /* else the application has just set a newer one */
			l->value[id] = value;
		push(b, i, id, value, t_us);
		leave(b, s);
		return;
	}
}

bool ulink_brain_poll(ulink_brain_t *b)
{
	uint32_t s = enter(b);
	uint8_t t = b->q_tail;
	if (t == b->q_head) {
		leave(b, s);
		return false;
	}
	uint8_t link = b->q[t].link, param = b->q[t].param;
	uint16_t value = b->q[t].value;
	b->event_time = b->q[t].t_us;
	b->q_tail = (uint8_t)((t + 1) % ULINK_BRAIN_QUEUE);
	leave(b, s);
	if (b->on_param)
		b->on_param(b->user, link, param, value);
	return true;
}

/* ---- setup ---- */

void ulink_brain_init(ulink_brain_t *b, const ulink_brain_port_t *port, void *ctx)
{
	memset(b, 0, sizeof(*b));
	b->port = port;
	b->ctx = ctx;
}

void ulink_brain_on_param(ulink_brain_t *b, ulink_param_cb_t cb, void *user)
{
	b->on_param = cb;
	b->user = user;
}

int ulink_brain_add_bus(ulink_brain_t *b, ulink_host_t *h)
{
	if (b->buses >= ULINK_BRAIN_MAX_BUSES)
		return -1;
	ulink_brain_bus_t *bus = &b->bus[b->buses];
	bus->brain = b;
	bus->host = h;
	bus->index = b->buses;
	ulink_host_on_event(h, on_event, bus);
	return b->buses++;
}

int ulink_brain_plug(ulink_brain_t *b, ulink_link_t *l, const ulink_contract_t *contract)
{
	if (b->links >= ULINK_BRAIN_MAX_LINKS)
		return -1;
	for (uint8_t g = 0; g < contract->nparams; g++)
		if ((unsigned)contract->params[g].first_id + contract->params[g].count > ULINK_BRAIN_MAX_PARAMS)
			return -1;
	memset(l, 0, sizeof(*l));
	l->contract = contract;
	l->node = -1;
	b->link[b->links] = l;
	return b->links++;
}

static bool is_type(const ulink_host_node_t *n, const ulink_contract_t *c)
{
	return n->present && n->id.vendor == c->vendor && n->id.module_type == c->module_type;
}

static bool claimed(const ulink_brain_t *b, uint8_t bus, int node)
{
	for (uint8_t i = 0; i < b->links; i++)
		if (b->link[i]->node == node && b->link[i]->bus == bus)
			return true;
	return false;
}

/* does the module have everything this group promises? It may have more. 1, 0, or < 0 on a bus error */
static int offers(ulink_host_t *h, uint8_t node, uint8_t guess, const ulink_desc_t *want)
{
	uint8_t groups = h->nodes[node].id.groups;
	for (uint8_t k = 0; k < groups; k++) {
		ulink_desc_t d;
		int r = ulink_host_desc(h, node, (uint8_t)((guess + k) % groups), &d);
		if (r != 0)
			return -1;
		if (d.first_id <= want->first_id && d.first_id + d.count >= want->first_id + want->count)
			return d.type == want->type && (d.flags & want->flags) == want->flags &&
			       ulink_desc_in_range(&d, want->min) && ulink_desc_in_range(&d, want->max);
	}
	return 0;
}

/* all values the application has set, once more */
static void resend(ulink_brain_t *b, ulink_link_t *l, bool clocked_only)
{
	uint32_t s = enter(b);
	for (unsigned id = 0; id < ULINK_BRAIN_MAX_PARAMS; id++)
		if (BIT_GET(l->owned, id) && (!clocked_only || (find(l, id)->flags & ULINK_P_SYNC)))
			BIT_SET(l->dirty, id);
	leave(b, s);
}

/* tell one module where the clock is. An edge during the transfer would leave it one tick off:
 * then once more */
static void send_position(ulink_brain_t *b, ulink_brain_bus_t *bus, uint8_t node)
{
	if (bus->host->nodes[node].line != ULINK_LINE_SYNC)
		return;
	uint32_t next;
	uint8_t tries = 3;
	do {
		uint32_t s = enter(b);
		bool running = b->running;
		uint16_t ppqn = b->ppqn;
		next = b->next_tick;
		leave(b, s);
		if (!ppqn)
			return;
		ulink_host_clock_node(bus->host, node, running, ppqn, next);
	} while (b->next_tick != next && --tries);
}

/* a module was found or restarted: check it, ask for its events, read it, give it its values */
static void bind(ulink_brain_t *b, uint8_t link)
{
	ulink_link_t *l = b->link[link];
	ulink_host_t *h = b->bus[l->bus].host;
	uint8_t node = (uint8_t)l->node;
	const ulink_contract_t *c = l->contract;
	const ulink_identity_t *id = &h->nodes[node].id;

	l->bound = false;
	l->mismatch = id->proto != ULINK_PROTO_VERSION || (id->flags & ULINK_F_BOOTLOADER);
	for (uint8_t g = 0; g < c->nparams && !l->mismatch; g++) {
		int r = offers(h, node, g, &c->params[g]);
		if (r < 0)
			return; /* bus error: the background check tries again */
		l->mismatch = r == 0;
	}
	if (l->mismatch)
		return;

	for (uint8_t g = 0; g < c->nparams; g++) {
		const ulink_desc_t *d = &c->params[g];
		if ((d->flags & ULINK_P_NOTIFY) && ulink_host_notify(h, node, d->first_id, d->count, true) != 0)
			return;
	}
	for (uint8_t g = 0; g < c->nparams; g++) {
		const ulink_desc_t *d = &c->params[g];
		for (uint8_t done = 0; (d->flags & ULINK_P_R) && done < d->count; ) {
			uint16_t v[ULINK_GET_MAX];
			uint8_t n = (uint8_t)(d->count - done > ULINK_GET_MAX ? ULINK_GET_MAX : d->count - done);
			if (ulink_host_get(h, node, (uint8_t)(d->first_id + done), v, n) != 0)
				return;
			uint32_t now = h->hal->micros ? h->hal->micros(h->ctx) : 0;
			uint32_t s = enter(b);
			for (uint8_t i = 0; i < n; i++, done++) {
				uint8_t p = (uint8_t)(d->first_id + done);
				if (BIT_GET(l->owned, p) || l->value[p] == v[i])
					continue;
				l->value[p] = v[i];
				/* it changed while the module was away, e.g. a button was released */
				if (l->seen && (d->flags & ULINK_P_NOTIFY))
					push(b, link, p, v[i], now);
			}
			leave(b, s);
		}
	}
	resend(b, l, false);
	l->seen = l->bound = true;
}

int ulink_brain_scan(ulink_brain_t *b)
{
	int found = 0, err = 0;
	for (uint8_t i = 0; i < b->buses; i++) {
		int r = ulink_host_enumerate(b->bus[i].host);
		if (r < 0)
			err = r;
		else
			found += r;
	}
	/* a module that is still there keeps its link */
	for (uint8_t i = 0; i < b->links; i++) {
		ulink_link_t *l = b->link[i];
		if (l->node >= 0 && !is_type(node_of(b, l), l->contract)) {
			l->bound = false;
			l->node = -1;
		}
	}
	for (uint8_t i = 0; i < b->links; i++) {
		ulink_link_t *l = b->link[i];
		for (uint8_t k = 0; k < b->buses && l->node < 0; k++)
			for (uint8_t n = 0; n < b->bus[k].host->max_nodes && l->node < 0; n++)
				if (is_type(&b->bus[k].host->nodes[n], l->contract) && !claimed(b, k, n)) {
					l->bus = k;
					l->node = n;
				}
		if (l->node >= 0)
			bind(b, i);
	}
	return err ? err : found;
}

int ulink_brain_flash(ulink_brain_t *b, uint8_t link, const uint8_t header[ULINK_HEADER_LEN],
                      ulink_image_read_t read, void *src, ulink_progress_cb_t progress, void *user)
{
	if (link >= b->links || b->link[link]->node < 0)
		return ULINK_E_ARG;
	ulink_link_t *l = b->link[link];
	ulink_brain_bus_t *bus = &b->bus[l->bus];
	l->bound = false;
	int r = ulink_host_flash(bus->host, (uint8_t)l->node, header, read, src, progress, user);
	send_position(b, bus, (uint8_t)l->node);
	bind(b, link);
	return r;
}

/* ---- values ---- */

bool ulink_brain_set(ulink_brain_t *b, uint8_t link, uint8_t param, uint16_t value)
{
	if (link >= b->links)
		return false;
	ulink_link_t *l = b->link[link];
	const ulink_contract_t *c = l->contract;
	const ulink_desc_t *d = find(l, param);
	if (!d || !(d->flags & ULINK_P_W) || !ulink_desc_in_range(d, value))
		return false;

	/* single outputs and their mask are one state, kept in the mask */
	bool single = c->mask_count && param >= c->mask_first && param < c->mask_first + c->mask_count;
	uint8_t key = single ? c->mask_id : param;
	bool trigger = d->type == ULINK_T_TRIGGER;
	bool changed = false;

	if (trigger && !l->bound)
		return false;
	uint32_t s = enter(b);
	if (trigger || !BIT_GET(l->owned, key) || l->value[param] != value) {
		changed = true;
		l->value[param] = value;
		BIT_SET(l->dirty, param);
		if (!trigger)
			BIT_SET(l->owned, key);
		if (single) {
			uint16_t bit = (uint16_t)(1u << (param - c->mask_first));
			l->value[key] = (uint16_t)(value ? l->value[key] | bit : l->value[key] & ~bit);
		} else if (c->mask_count && param == c->mask_id) {
			for (uint8_t i = 0; i < c->mask_count; i++) {
				l->value[c->mask_first + i] = (value >> i) & 1;
				BIT_CLR(l->dirty, c->mask_first + i); /* older than this write */
			}
		}
	}
	leave(b, s);
	if (changed && l->bound)
		wake(b, l->bus);
	return true;
}

uint16_t ulink_brain_get(ulink_brain_t *b, uint8_t link, uint8_t param)
{
	if (link >= b->links || param >= ULINK_BRAIN_MAX_PARAMS)
		return 0;
	uint32_t s = enter(b);
	uint16_t v = b->link[link]->value[param];
	leave(b, s);
	return v;
}

uint8_t ulink_brain_state(const ulink_brain_t *b, uint8_t link)
{
	if (link >= b->links)
		return ULINK_LINK_MISSING;
	const ulink_link_t *l = b->link[link];
	const ulink_host_node_t *n = node_of(b, l);
	if (!n || n->fails >= MAX_FAILS)
		return ULINK_LINK_MISSING;
	if (l->mismatch)
		return ULINK_LINK_MISMATCH;
	if (!l->bound)
		return ULINK_LINK_MISSING;
	return n->flags & ULINK_F_OUTPUTS_OFF ? ULINK_LINK_OUTPUTS_OFF : ULINK_LINK_READY;
}

void ulink_brain_clock(ulink_brain_t *b, bool running, uint16_t ppqn, uint32_t next_tick)
{
	uint32_t s = enter(b);
	b->ppqn = ppqn;
	b->next_tick = next_tick;
	b->running = running;
	for (uint8_t i = 0; i < b->buses; i++)
		b->bus[i].clock_due = b->bus[i].host->line == ULINK_LINE_SYNC;
	leave(b, s);
	for (uint8_t i = 0; i < b->buses; i++)
		if (b->bus[i].clock_due)
			wake(b, i);
}

/* ---- the bus ---- */

/* take the next up to 16 values of one kind. 0 = nothing left */
static uint16_t next_frame(ulink_brain_t *b, ulink_link_t *l, uint8_t sync, uint8_t *id, uint16_t *v)
{
	uint16_t mask = 0;
	uint8_t n = 0;
	unsigned first = 0;
	uint32_t s = enter(b);
	for (unsigned i = 0; i < ULINK_BRAIN_MAX_PARAMS && (!mask || i < first + ULINK_MASK_MAX); i++) {
		if (!(i & 7) && !l->dirty[i >> 3]) {
			i += 7;
			continue;
		}
		if (!BIT_GET(l->dirty, i) || (find(l, i)->flags & ULINK_P_SYNC) != sync)
			continue;
		if (!mask)
			first = i;
		mask |= (uint16_t)(1u << (i - first));
		v[n++] = l->value[i];
		BIT_CLR(l->dirty, i);
	}
	leave(b, s);
	*id = (uint8_t)first;
	return mask;
}

static void flush_link(ulink_brain_t *b, ulink_link_t *l, uint8_t sync)
{
	ulink_host_t *h = b->bus[l->bus].host;
	ulink_host_node_t *node = &h->nodes[l->node];
	uint16_t v[ULINK_MASK_MAX];
	uint8_t id;
	/* bounded: another task may go on setting values */
	for (uint8_t left = ULINK_BRAIN_MAX_PARAMS / 8; left && node->fails < MAX_FAILS; left--) {
		uint16_t mask = next_frame(b, l, sync, &id, v);
		if (!mask)
			return;
		int r = sync && b->running ? ulink_host_stage(h, (uint8_t)l->node, id, mask, v)
		                           : ulink_host_set_mask(h, (uint8_t)l->node, id, mask, v);
		if (r >= 0)
			continue;
		uint32_t s = enter(b);
		for (uint8_t i = 0; i < ULINK_MASK_MAX; i++)
			if ((mask >> i) & 1)
				BIT_SET(l->dirty, id + i);
		b->errors++;
		leave(b, s);
		node->fails++;
		return;
	}
}

/* in the order of plug: first what waits for the next edge, then the rest (LEDs, settings) */
static void flush(ulink_brain_t *b, uint8_t bus)
{
	static const uint8_t pass[2] = { ULINK_P_SYNC, 0 };
	for (uint8_t p = 0; p < 2; p++)
		for (uint8_t i = 0; i < b->links; i++)
			if (b->link[i]->bound && b->link[i]->bus == bus)
				flush_link(b, b->link[i], pass[p]);
}

static void send_clock(ulink_brain_t *b, ulink_brain_bus_t *bus)
{
	bus->clock_due = false;
	for (uint8_t i = 0; i < bus->host->max_nodes; i++)
		if (bus->host->nodes[i].present)
			send_position(b, bus, i);
	/* the modules dropped everything that was waiting for an edge */
	for (uint8_t i = 0; i < b->links; i++)
		if (b->link[i]->bound && b->link[i]->bus == bus->index)
			resend(b, b->link[i], true);
}

static void check(ulink_brain_t *b, ulink_brain_bus_t *bus)
{
	int i = ulink_host_check(bus->host);
	ulink_host_node_t *n = i < 0 ? NULL : &bus->host->nodes[i];
	if (!n || n->fails)
		return;
	bool restarted = n->restarted, damaged = n->damaged;
	n->restarted = n->damaged = false;

	if (n->needs_clock)
		send_position(b, bus, (uint8_t)i);
	for (uint8_t k = 0; k < b->links; k++) {
		ulink_link_t *l = b->link[k];
		if (l->bus != bus->index || l->node != i)
			continue;
		if (restarted || (!l->bound && !l->mismatch))
			bind(b, k);
		else if (damaged && l->bound)
			resend(b, l, false);
	}
}

void ulink_brain_service(ulink_brain_t *b, uint8_t bus_index)
{
	if (bus_index >= b->buses)
		return;
	ulink_brain_bus_t *bus = &b->bus[bus_index];
	ulink_host_t *h = bus->host;

	if (bus->clock_due)
		send_clock(b, bus);
	flush(b, bus_index);

	if (h->line == ULINK_LINE_IRQ) {
		ulink_host_service(h);
	} else {
		/* one short read at a time: an output never waits for more than one */
		uint8_t left = READS_PER_CALL;
		while (ulink_host_service_one(h) > 0 && --left)
			flush(b, bus_index);
	}

	uint32_t now = h->hal->micros ? h->hal->micros(h->ctx) : 0;
	if (now - bus->t_check >= CHECK_US) {
		bus->t_check = now;
		check(b, bus);
		flush(b, bus_index);
	}
}
