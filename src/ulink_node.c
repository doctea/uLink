/*
 * uLink — expander (node) side (see ulink_node.h)
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "ulink_node.h"
#include <string.h>

#define BIT_GET(m, i) (((m)[(i) >> 3] >> ((i) & 7)) & 1)
#define BIT_SET(m, i) ((m)[(i) >> 3] |= (uint8_t)(1 << ((i) & 7)))
#define BIT_CLR(m, i) ((m)[(i) >> 3] &= (uint8_t)~(1 << ((i) & 7)))

#define QMASK (ULINK_NODE_QUEUE - 1)

static uint32_t now_us(ulink_node_t *n)
{
	return n->t.hal && n->t.hal->micros ? n->t.hal->micros(n->t.ctx) : 0;
}

static uint8_t queue_count(const ulink_node_t *n)
{
	return (uint8_t)((n->head - n->tail) & 0xFF);
}

static void update_irq(ulink_node_t *n)
{
	uint8_t c = queue_count(n);
	n->t.evt_count = c;
	/* pin 3 may be SYNC on this port: never touch it unless the host made it IRQ */
	if (n->t.line == ULINK_LINE_IRQ)
		n->t.hal->irq(n->t.ctx, c > 0);
}

bool ulink_node_init(ulink_node_t *n, const ulink_target_hal_t *hal, void *ctx,
                     const ulink_identity_t *id, const ulink_contract_t *contract, uint8_t persisted_addr)
{
	ulink_identity_t ident = *id;
	const ulink_desc_t *groups = contract->params;
	uint8_t ngroups = contract->nparams;
	memset(n, 0, sizeof(*n));
	for (uint8_t g = 0; g < ngroups; g++)
		if (groups[g].count == 0 || (unsigned)groups[g].first_id + groups[g].count > ULINK_NODE_MAX_PARAMS)
			return false;
	ident.vendor = contract->vendor;
	ident.module_type = contract->module_type;
	ident.groups = ngroups;
	if (hal && hal->line)
		ident.caps |= ULINK_CAP_SYNC;
	n->groups = groups;
	n->ngroups = ngroups;
	ulink_node_link_mask(n, contract->mask_id, contract->mask_first, contract->mask_count);
	for (uint8_t g = 0; g < ngroups; g++) {
		const ulink_desc_t *d = &groups[g];
		if ((d->flags & ULINK_P_NOTIFY) && hal && hal->irq)
			ident.caps |= ULINK_CAP_IRQ; /* an output-only module is never polled */
		for (uint8_t i = 0; i < d->count; i++) {
			uint8_t pid = (uint8_t)(d->first_id + i);
			n->value[pid] = ulink_desc_in_range(d, 0) ? 0 : d->min;
			if ((d->flags & ULINK_P_NOTIFY) && (d->flags & ULINK_P_NOTIFY_ON))
				BIT_SET(n->notify, pid);
		}
	}
	ulink_target_init(&n->t, hal, ctx, &ident, persisted_addr, false);
	if (hal && hal->irq)
		hal->irq(ctx, false); /* released until the host enables pin 3 */
	return true;
}

void ulink_node_set_callbacks(ulink_node_t *n, ulink_write_cb_t on_write, ulink_sync_cb_t on_sync, void *user)
{
	n->on_write = on_write;
	n->on_sync = on_sync;
	n->user = user;
}

void ulink_node_on_stage(ulink_node_t *n, ulink_write_cb_t on_stage)
{
	n->on_stage = on_stage;
}

void ulink_node_link_mask(ulink_node_t *n, uint8_t mask_id, uint8_t first_id, uint8_t count)
{
	n->mask_id = mask_id;
	n->mask_first = first_id;
	n->mask_count = count > 16 ? 16 : count;
}

void ulink_node_set_outputs_off(ulink_node_t *n, bool off)
{
	n->t.outputs_off = off;
}

const ulink_desc_t *ulink_node_find(const ulink_node_t *n, uint8_t id)
{
	return ulink_desc_find(n->groups, n->ngroups, id);
}

static bool is_linked(const ulink_node_t *n, uint8_t id)
{
	return id >= n->mask_first && id < n->mask_first + n->mask_count;
}

static void apply_write(ulink_node_t *n, uint8_t id, uint16_t v, bool report)
{
	if (n->mask_count) {
		if (id == n->mask_id) {
			for (uint8_t i = 0; i < n->mask_count; i++)
				n->value[n->mask_first + i] = (v >> i) & 1;
		} else if (is_linked(n, id)) {
			uint16_t bit = (uint16_t)(1u << (id - n->mask_first));
			n->value[id] = v;
			id = n->mask_id;
			v = (uint16_t)(v ? n->value[id] | bit : n->value[id] & ~bit);
		}
	}
	n->value[id] = v;
	if (!report)
		return; /* the edge already fired it: the main loop must not write it again */
	ULINK_CRITICAL_BEGIN(); /* SYNC may interrupt the I2C ISR here */
	BIT_SET(n->dirty, id);
	ULINK_CRITICAL_END();
	if (n->on_write)
		n->on_write(n->user, id, v);
}

static bool valid_id(unsigned pid)
{
	return pid < ULINK_NODE_MAX_PARAMS;
}

static const ulink_desc_t *find_id(const ulink_node_t *n, unsigned id)
{
	return ulink_desc_find(n->groups, n->ngroups, id);
}

static void set_staged(ulink_node_t *n, uint8_t id, bool on)
{
	ULINK_CRITICAL_BEGIN();
	if (on)
		BIT_SET(n->staged_mask, id);
	else
		BIT_CLR(n->staged_mask, id);
	ULINK_CRITICAL_END();
}

/* a live write to one gate also goes into the mask that waits for the next edge, or that edge
 * would undo it */
static void patch_staged_mask(ulink_node_t *n, uint8_t id, bool on)
{
	uint16_t bit = (uint16_t)(1u << (id - n->mask_first)), v = 0;
	bool waiting;
	ULINK_CRITICAL_BEGIN();
	waiting = BIT_GET(n->staged_mask, n->mask_id) != 0;
	if (waiting) {
		v = (uint16_t)(on ? n->staged[n->mask_id] | bit : n->staged[n->mask_id] & ~bit);
		n->staged[n->mask_id] = v;
	}
	ULINK_CRITICAL_END();
	if (waiting && n->on_stage)
		n->on_stage(n->user, n->mask_id, v);
}

/* SET, SET_MASK and STAGE. Bit i of sel: a value for id + i is present, in order, in v */
static uint8_t write_values(ulink_node_t *n, uint8_t id, uint32_t sel, const uint8_t *v, bool stage)
{
	if (stage && n->t.line != ULINK_LINE_SYNC)
		return ULINK_DENIED; /* no edge would ever apply it */
	/* validate everything first: a write is applied whole or not at all */
	const uint8_t *p = v;
	for (unsigned i = 0; i < 32; i++) {
		if (!((sel >> i) & 1))
			continue;
		const ulink_desc_t *d = find_id(n, id + i);
		if (!d)
			return ULINK_BAD_ARG;
		if (!(d->flags & ULINK_P_W) || (stage && (!(d->flags & ULINK_P_SYNC) || is_linked(n, (uint8_t)(id + i)))))
			return ULINK_DENIED;
		if (!ulink_desc_in_range(d, ulink_get16(p)))
			return ULINK_BAD_ARG;
		p += 2;
	}
	/* a write replaces what was staged before. Dropping the old marks first, and setting the
	 * new ones last, means an edge in the middle of this can't apply half a frame */
	for (unsigned i = 0; i < 32; i++)
		if ((sel >> i) & 1)
			set_staged(n, (uint8_t)(id + i), false);
	p = v;
	for (unsigned i = 0; i < 32; i++) {
		if (!((sel >> i) & 1))
			continue;
		uint8_t pid = (uint8_t)(id + i);
		uint16_t val = ulink_get16(p);
		p += 2;
		if (!stage) {
			apply_write(n, pid, val, true);
			if (is_linked(n, pid))
				patch_staged_mask(n, pid, val != 0);
			continue;
		}
		n->staged[pid] = val;
		if (n->on_stage)
			n->on_stage(n->user, pid, val);
	}
	if (stage) {
		ULINK_CRITICAL_BEGIN();
		for (unsigned i = 0; i < 32; i++)
			if ((sel >> i) & 1)
				BIT_SET(n->staged_mask, id + i);
		ULINK_CRITICAL_END();
	}
	return ULINK_OK;
}

static uint8_t do_set(ulink_node_t *n, const ulink_req_t *r)
{
	if (r->len < 3 || ((r->len - 1) & 1))
		return ULINK_BAD_LEN;
	uint8_t count = (uint8_t)((r->len - 1) / 2);
	if (count > ULINK_SET_MAX)
		return ULINK_BAD_LEN;
	return write_values(n, r->p[0], 0xFFFFFFFFUL >> (32 - count), r->p + 1, false);
}

static uint8_t do_set_mask(ulink_node_t *n, const ulink_req_t *r, bool stage)
{
	if (r->len < 5)
		return ULINK_BAD_LEN;
	uint16_t sel = ulink_get16(r->p + 1);
	uint8_t count = 0;
	for (uint16_t m = sel; m; m &= (uint16_t)(m - 1))
		count++;
	if (r->len != 3 + 2 * count)
		return ULINK_BAD_LEN;
	return write_values(n, r->p[0], sel, r->p + 3, stage);
}

static uint8_t do_line(ulink_node_t *n, const ulink_req_t *r)
{
	if (r->len != 1)
		return ULINK_BAD_LEN;
	uint8_t mode = r->p[0];
	const ulink_target_hal_t *hal = n->t.hal;
	if (mode > ULINK_LINE_SYNC)
		return ULINK_BAD_ARG;
	if (mode == ULINK_LINE_IRQ ? !(n->t.id.caps & ULINK_CAP_IRQ) : mode == ULINK_LINE_SYNC && !(n->t.id.caps & ULINK_CAP_SYNC))
		return ULINK_DENIED;
	if (n->t.line == ULINK_LINE_IRQ && mode != ULINK_LINE_IRQ)
		hal->irq(n->t.ctx, false);
	n->t.line = mode;
	n->t.line_known = true;
	if (hal && hal->line)
		hal->line(n->t.ctx, mode);
	update_irq(n);
	return ULINK_OK;
}

static uint8_t do_clock(ulink_node_t *n, const ulink_req_t *r)
{
	if (r->len != ULINK_CLOCK_LEN)
		return ULINK_BAD_LEN;
	/* what is staged belonged to another position: drop it, and put the live value back into
	 * hardware that was loaded with it. A trigger has no live value: loading its last one would
	 * fire it again on the next edge */
	for (unsigned id = 0; id < ULINK_NODE_MAX_PARAMS; id++) {
		if (!BIT_GET(n->staged_mask, id))
			continue;
		set_staged(n, (uint8_t)id, false);
		if (n->on_stage) {
			const ulink_desc_t *d = find_id(n, id);
			n->on_stage(n->user, (uint8_t)id, d && d->type == ULINK_T_TRIGGER ? 0 : n->value[id]);
		}
	}
	n->ppqn = ulink_get16(r->p + 1);
	n->next_tick = ulink_get32(r->p + 3);
	n->running = r->p[0] != 0;
	return ULINK_OK;
}

static uint8_t do_get(ulink_node_t *n, const ulink_req_t *r, bool *replied)
{
	if (r->len != 2)
		return ULINK_BAD_LEN;
	uint8_t id = r->p[0], count = r->p[1];
	if (count == 0 || count > ULINK_GET_MAX)
		return ULINK_BAD_ARG;
	uint8_t out[ULINK_GET_MAX * 2];
	for (uint8_t i = 0; i < count; i++) {
		unsigned pid = (unsigned)id + i;
		const ulink_desc_t *d = find_id(n, pid);
		if (!d)
			return ULINK_BAD_ARG;
		if (!(d->flags & ULINK_P_R))
			return ULINK_DENIED;
		ulink_put16(out + 2 * i, n->value[pid]);
	}
	ulink_target_reply(&n->t, ULINK_OK, r->cmd, out, (uint8_t)(count * 2));
	*replied = true;
	return ULINK_OK;
}

static uint8_t do_notify(ulink_node_t *n, const ulink_req_t *r)
{
	if (r->len != 3)
		return ULINK_BAD_LEN;
	unsigned id = r->p[0], count = r->p[1];
	if (id + count > 256)
		return ULINK_BAD_ARG;
	for (unsigned pid = id; pid < id + count && pid < ULINK_NODE_MAX_PARAMS; pid++) {
		const ulink_desc_t *d = ulink_node_find(n, (uint8_t)pid);
		if (!d || !(d->flags & ULINK_P_NOTIFY))
			continue;
		if (r->p[2])
			BIT_SET(n->notify, pid);
		else
			BIT_CLR(n->notify, pid);
	}
	return ULINK_OK;
}

static uint8_t do_event_read(ulink_node_t *n, const ulink_req_t *r, bool *replied)
{
	if (r->len != 2)
		return ULINK_BAD_LEN;
	uint8_t max = r->p[0], ack = r->p[1];
	if (max == 0 || max > ULINK_EVENT_READ_MAX)
		return ULINK_BAD_ARG;

	/* resend the batch in flight unless the host acknowledged it */
	if (!(n->inflight_n && ack != n->inflight_seq)) {
		uint8_t c = 0;
		while (c < max && n->tail != n->head) {
			n->inflight[c++] = n->q[n->tail & QMASK];
			n->tail++;
		}
		n->inflight_n = c;
		if (c) {
			n->seq = (uint8_t)(n->seq == 255 ? 1 : n->seq + 1);
			n->inflight_seq = n->seq;
		} else {
			n->inflight_seq = 0;
		}
	}

	uint8_t out[ULINK_EVENT_HDR_LEN + ULINK_EVENT_READ_MAX * ULINK_EVENT_LEN];
	out[0] = n->inflight_seq;
	ulink_put16(out + 1, (uint16_t)(now_us(n) / ULINK_TICK_US));
	out[3] = n->inflight_n;
	uint8_t *e = out + ULINK_EVENT_HDR_LEN;
	for (uint8_t i = 0; i < n->inflight_n; i++, e += ULINK_EVENT_LEN) {
		e[0] = n->inflight[i].id;
		ulink_put16(e + 1, n->inflight[i].value);
		ulink_put16(e + 3, n->inflight[i].t);
	}
	update_irq(n);
	ulink_target_reply(&n->t, ULINK_OK, r->cmd, out, (uint8_t)(e - out));
	*replied = true;
	return ULINK_OK;
}

void ulink_node_sync(ulink_node_t *n)
{
	if (n->t.line != ULINK_LINE_SYNC)
		return;
	uint32_t tick = n->next_tick;
	n->next_tick = tick + 1;
	if (n->on_sync)
		n->on_sync(n->user, tick);
	for (unsigned i = 0; i < ULINK_NODE_MAX_PARAMS / 8; i++) {
		uint8_t m = n->staged_mask[i];
		if (!m)
			continue;
		n->staged_mask[i] = 0;
		for (unsigned b = 0; b < 8; b++)
			if ((m >> b) & 1)
				apply_write(n, (uint8_t)(i * 8 + b), n->staged[i * 8 + b], !n->on_stage);
	}
}

void ulink_node_on_receive(ulink_node_t *n, bool gc, const uint8_t *buf, uint8_t len)
{
	ulink_req_t r;
	if (len == 0)
		return; /* address-only probe */
	uint8_t result = ulink_target_parse(&n->t, gc, buf, len, &r);
	bool replied = false;

	if (gc) {
		/* broadcast: no response, never touches the prepared one */
		if (result == ULINK_OK)
			ulink_target_handle_common(&n->t, &r, &result, &replied); /* EVICT */
		return;
	}

	if (result == ULINK_OK && !ulink_target_handle_common(&n->t, &r, &result, &replied)) {
		switch (r.cmd) {
		case ULINK_PARAM_DESC:
			if (r.len != 1) {
				result = ULINK_BAD_LEN;
			} else if (r.p[0] >= n->ngroups) {
				result = ULINK_BAD_ARG;
			} else {
				uint8_t out[ULINK_DESC_LEN];
				ulink_desc_encode(&n->groups[r.p[0]], out);
				ulink_target_reply(&n->t, ULINK_OK, r.cmd, out, ULINK_DESC_LEN);
				replied = true;
			}
			break;
		case ULINK_PARAM_GET:    result = do_get(n, &r, &replied); break;
		case ULINK_PARAM_SET:    result = do_set(n, &r); break;
		case ULINK_PARAM_NOTIFY: result = do_notify(n, &r); break;
		case ULINK_PARAM_SET_MASK: result = do_set_mask(n, &r, false); break;
		case ULINK_PARAM_STAGE:  result = do_set_mask(n, &r, true); break;
		case ULINK_SYS_LINE:     result = do_line(n, &r); break;
		case ULINK_CLOCK_SET:    result = do_clock(n, &r); break;
		case ULINK_EVENT_READ:   result = do_event_read(n, &r, &replied); break;
		default:                 result = ULINK_BAD_CMD; break;
		}
	}
	ulink_target_finish(&n->t, r.cmd, result, replied);
}

uint8_t ulink_node_response(ulink_node_t *n, const uint8_t **buf)
{
	*buf = n->t.resp;
	return n->t.resp_len;
}

void ulink_node_poll(ulink_node_t *n)
{
	ulink_target_poll(&n->t);
}

void ulink_node_post_at(ulink_node_t *n, uint8_t id, uint16_t value, uint32_t t_us)
{
	if (!valid_id(id))
		return;
	uint16_t old = n->value[id];
	n->value[id] = value;
	if (old == value || !BIT_GET(n->notify, id))
		return;
	if (queue_count(n) >= ULINK_NODE_QUEUE) {
		if (n->t.drops < 255)
			n->t.drops++;
		return;
	}
	ulink_event_t *e = &n->q[n->head & QMASK];
	e->id = id;
	e->value = value;
	e->t = (uint16_t)(t_us / ULINK_TICK_US);
	n->head++; /* publish after the slot is written */
	update_irq(n);
}

void ulink_node_post(ulink_node_t *n, uint8_t id, uint16_t value)
{
	ulink_node_post_at(n, id, value, now_us(n));
}

uint16_t ulink_node_value(const ulink_node_t *n, uint8_t id)
{
	return valid_id(id) ? n->value[id] : 0;
}

bool ulink_node_take_dirty(ulink_node_t *n, uint8_t *id)
{
	for (uint8_t i = 0; i < ULINK_NODE_MAX_PARAMS / 8; i++) {
		uint8_t m = n->dirty[i];
		if (!m)
			continue;
		uint8_t b = 0;
		while (!(m & (1 << b)))
			b++;
		ULINK_CRITICAL_BEGIN();
		n->dirty[i] &= (uint8_t)~(1 << b); /* the ISR may set other bits of this byte */
		ULINK_CRITICAL_END();
		*id = (uint8_t)(i * 8 + b);
		return true;
	}
	return false;
}
