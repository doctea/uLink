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
	if (n->t.hal && n->t.hal->irq)
		n->t.hal->irq(n->t.ctx, c > 0);
}

bool ulink_node_init(ulink_node_t *n, const ulink_target_hal_t *hal, void *ctx,
                     const ulink_identity_t *id, const ulink_desc_t *groups, uint8_t ngroups,
                     uint8_t persisted_addr)
{
	ulink_identity_t ident = *id;
	memset(n, 0, sizeof(*n));
	for (uint8_t g = 0; g < ngroups; g++)
		if (groups[g].count == 0 || (unsigned)groups[g].first_id + groups[g].count > ULINK_NODE_MAX_PARAMS)
			return false;
	ident.groups = ngroups;
	ident.caps |= ULINK_CAP_LATCH;
	if (hal && hal->irq)
		ident.caps |= ULINK_CAP_IRQ;
	n->groups = groups;
	n->ngroups = ngroups;
	for (uint8_t g = 0; g < ngroups; g++) {
		const ulink_desc_t *d = &groups[g];
		for (uint8_t i = 0; i < d->count; i++) {
			uint8_t pid = (uint8_t)(d->first_id + i);
			n->value[pid] = d->min;
			if ((d->flags & ULINK_P_NOTIFY) && (d->flags & ULINK_P_NOTIFY_ON))
				BIT_SET(n->notify, pid);
		}
	}
	ulink_target_init(&n->t, hal, ctx, &ident, persisted_addr, false);
	update_irq(n);
	return true;
}

void ulink_node_set_callbacks(ulink_node_t *n, ulink_write_cb_t on_write, ulink_sync_cb_t on_sync, void *user)
{
	n->on_write = on_write;
	n->on_sync = on_sync;
	n->user = user;
}

const ulink_desc_t *ulink_node_find(const ulink_node_t *n, uint8_t id)
{
	for (uint8_t g = 0; g < n->ngroups; g++) {
		const ulink_desc_t *d = &n->groups[g];
		if (id >= d->first_id && id < d->first_id + d->count)
			return d;
	}
	return NULL;
}

static bool in_range(const ulink_desc_t *d, uint16_t v)
{
	if (d->type == ULINK_T_S16)
		return (int16_t)v >= (int16_t)d->min && (int16_t)v <= (int16_t)d->max;
	if (d->type == ULINK_T_BITS16 || d->type == ULINK_T_TRIGGER)
		return true;
	return v >= d->min && v <= d->max;
}

static void apply_write(ulink_node_t *n, uint8_t id, uint16_t v)
{
	n->value[id] = v;
	BIT_SET(n->dirty, id);
	if (n->on_write)
		n->on_write(n->user, id, v);
}

static uint8_t do_set(ulink_node_t *n, const ulink_req_t *r)
{
	if (r->len < 3 || ((r->len - 1) & 1))
		return ULINK_BAD_LEN;
	uint8_t id = r->p[0];
	uint8_t count = (uint8_t)((r->len - 1) / 2);
	if (count > ULINK_SET_MAX)
		return ULINK_BAD_LEN;
	/* validate everything first: a SET is applied whole or not at all */
	for (uint8_t i = 0; i < count; i++) {
		unsigned pid = (unsigned)id + i;
		const ulink_desc_t *d = pid < ULINK_NODE_MAX_PARAMS ? ulink_node_find(n, (uint8_t)pid) : NULL;
		if (!d)
			return ULINK_BAD_ARG;
		if (!(d->flags & ULINK_P_W))
			return ULINK_DENIED;
		if (!in_range(d, ulink_get16(r->p + 1 + 2 * i)))
			return ULINK_BAD_ARG;
	}
	for (uint8_t i = 0; i < count; i++) {
		uint8_t pid = (uint8_t)(id + i);
		uint16_t v = ulink_get16(r->p + 1 + 2 * i);
		if (ulink_node_find(n, pid)->flags & ULINK_P_LATCHED) {
			n->staged[pid] = v;
			BIT_SET(n->staged_mask, pid);
		} else {
			apply_write(n, pid, v);
		}
	}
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
		const ulink_desc_t *d = pid < ULINK_NODE_MAX_PARAMS ? ulink_node_find(n, (uint8_t)pid) : NULL;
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

static void do_sync(ulink_node_t *n, const ulink_req_t *r)
{
	if (r->cmd == ULINK_SYNC_LATCH) {
		for (uint8_t pid = 0; pid < ULINK_NODE_MAX_PARAMS; pid++) {
			if (BIT_GET(n->staged_mask, pid)) {
				BIT_CLR(n->staged_mask, pid);
				apply_write(n, pid, n->staged[pid]);
			}
		}
	}
	if (n->on_sync)
		n->on_sync(n->user, r->cmd, r->p, r->len);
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
		if (result == ULINK_OK && ULINK_SVC(r.cmd) == ULINK_SVC_SYNC && !(r.cmd & 1))
			do_sync(n, &r);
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
	if (id >= ULINK_NODE_MAX_PARAMS)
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
	return id < ULINK_NODE_MAX_PARAMS ? n->value[id] : 0;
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
