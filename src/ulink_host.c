/*
 * uLink — host (brain) side (see ulink_host.h)
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "ulink_host.h"
#include <string.h>

#define ENUM_ROUNDS 8

void ulink_host_init(ulink_host_t *h, const ulink_host_hal_t *hal, void *ctx,
                     ulink_host_node_t *nodes, uint8_t max_nodes)
{
	memset(h, 0, sizeof(*h));
	h->hal = hal;
	h->ctx = ctx;
	h->nodes = nodes;
	h->max_nodes = max_nodes;
	h->retries = 2;
	h->event_batch = 4;
	h->irq_rounds = 4;
	h->poll_us = 2000;
	h->line = hal->irq_asserted ? ULINK_LINE_IRQ : ULINK_LINE_OFF;
	memset(nodes, 0, sizeof(*nodes) * max_nodes);
}

void ulink_host_on_event(ulink_host_t *h, ulink_event_cb_t cb, void *user)
{
	h->on_event = cb;
	h->user = user;
}

void ulink_host_skip(ulink_host_t *h, const uint8_t *addrs, uint8_t n)
{
	h->skip = addrs;
	h->nskip = n > ULINK_EVICT_MAX ? ULINK_EVICT_MAX : n;
}

static bool skipped(const ulink_host_t *h, uint8_t addr)
{
	return h->nskip && memchr(h->skip, addr, h->nskip);
}

const uint8_t *ulink_host_payload(const ulink_host_t *h)
{
	return h->resp + 3;
}

static void delay(ulink_host_t *h, uint32_t ms)
{
	if (h->hal->delay_ms)
		h->hal->delay_ms(h->ctx, ms);
}

static uint8_t build_req(uint8_t *req, uint8_t addr, uint8_t cmd, const uint8_t *p, uint8_t len)
{
	uint8_t a = (uint8_t)(addr << 1);
	req[0] = cmd;
	req[1] = len;
	if (len)
		memcpy(req + 2, p, len);
	req[2 + len] = ulink_crc8(ulink_crc8(0, &a, 1), req, (size_t)len + 2);
	return (uint8_t)(len + ULINK_REQ_OVERHEAD);
}

int ulink_host_send(ulink_host_t *h, uint8_t addr, uint8_t cmd, const uint8_t *p, uint8_t len)
{
	uint8_t req[ULINK_MAX_REQ];
	if (len > ULINK_MAX_PAYLOAD)
		return ULINK_E_ARG;
	uint8_t n = build_req(req, addr, cmd, p, len);
	for (uint8_t i = 0; i <= h->retries; i++)
		if (h->hal->xfer(h->ctx, addr, req, n, NULL, 0) >= 0)
			return 0;
	return ULINK_E_BUS;
}

static int check_resp(ulink_host_t *h, uint8_t addr, uint8_t cmd, uint8_t expect_max)
{
	uint8_t plen = h->resp[2];
	if (plen > expect_max)
		return ULINK_E_PEC; /* garbage length: corruption or two nodes talking */
	uint8_t a = (uint8_t)((addr << 1) | 1);
	if (ulink_crc8(ulink_crc8(0, &a, 1), h->resp, (size_t)plen + 3) != h->resp[plen + 3])
		return ULINK_E_PEC;
	if (h->resp[1] != cmd)
		return ULINK_E_PROTO;
	h->resp_len = plen;
	return h->resp[0];
}

int ulink_host_query(ulink_host_t *h, uint8_t addr, uint8_t cmd, const uint8_t *p, uint8_t len, uint8_t expect_max)
{
	uint8_t req[ULINK_MAX_REQ];
	if (len > ULINK_MAX_PAYLOAD || expect_max > ULINK_MAX_PAYLOAD)
		return ULINK_E_ARG;
	uint8_t n = build_req(req, addr, cmd, p, len);
	/* a failed request is answered with a STATUS payload: always leave room for it */
	if (expect_max < ULINK_STATUS_LEN)
		expect_max = ULINK_STATUS_LEN;
	int r = ULINK_E_BUS;
	for (uint8_t i = 0; i <= h->retries; i++) {
		if (h->hal->xfer(h->ctx, addr, req, n, h->resp, (size_t)expect_max + ULINK_RESP_OVERHEAD) < 0) {
			r = ULINK_E_BUS;
			continue;
		}
		r = check_resp(h, addr, cmd, expect_max);
		if (r >= 0 && r != ULINK_BAD_PEC)
			return r;
	}
	return r;
}

int ulink_host_identify(ulink_host_t *h, uint8_t addr, ulink_identity_t *id)
{
	int r = ulink_host_query(h, addr, ULINK_SYS_IDENTIFY, NULL, 0, ULINK_IDENTIFY_LEN);
	if (r < 0)
		return r;
	if (r != ULINK_OK || h->resp_len != ULINK_IDENTIFY_LEN)
		return ULINK_E_PROTO;
	ulink_identity_decode(id, ulink_host_payload(h));
	return 0;
}

/* another protocol version or a bootloader can only be flashed */
static bool runs_app(const ulink_host_node_t *n)
{
	return n->id.proto == ULINK_PROTO_VERSION && !(n->id.flags & ULINK_F_BOOTLOADER);
}

static ulink_host_node_t *node_at(ulink_host_t *h, uint8_t node)
{
	/* another protocol version can only be reflashed */
	return node < h->max_nodes && h->nodes[node].present && h->nodes[node].id.proto == ULINK_PROTO_VERSION
	       ? &h->nodes[node] : NULL;
}

/* slot of this UID if seen before (stable indexes), else a never used one, else any free */
static int slot_for(ulink_host_t *h, const uint8_t *uid)
{
	int unused = -1, freed = -1;
	for (uint8_t i = 0; i < h->max_nodes; i++) {
		ulink_host_node_t *n = &h->nodes[i];
		if (n->id.proto && memcmp(n->id.uid, uid, ULINK_UID_LEN) == 0)
			return i;
		if (!n->id.proto && unused < 0)
			unused = i;
		if (!n->present && freed < 0)
			freed = i;
	}
	return unused >= 0 ? unused : freed;
}

static int add_node(ulink_host_t *h, uint8_t addr, const ulink_identity_t *id)
{
	int s = slot_for(h, id->uid);
	if (s < 0)
		return -1;
	ulink_host_node_t *n = &h->nodes[s];
	bool same = n->id.proto && memcmp(n->id.uid, id->uid, ULINK_UID_LEN) == 0;
	n->present = true;
	n->addr = addr;
	n->id = *id;
	n->errors = 0;
	n->retry = n->more = false;
	if (!same)
		n->ack_seq = 0;
	return s;
}

static bool addr_used(ulink_host_t *h, uint8_t addr)
{
	for (uint8_t i = 0; i < h->max_nodes; i++)
		if (h->nodes[i].present && h->nodes[i].addr == addr)
			return true;
	return false;
}

static uint8_t alloc_addr(ulink_host_t *h)
{
	for (uint8_t a = ULINK_ADDR_ASSIGNED_FIRST; a <= ULINK_ADDR_ASSIGNED_LAST; a++)
		if (!addr_used(h, a) && !skipped(h, a))
			return a;
	return 0;
}

static int status_at(ulink_host_t *h, uint8_t addr, uint8_t *status);

/* move modules off the addresses of other chips, where the scan would never find them */
static void evict(ulink_host_t *h, uint8_t seed)
{
	uint8_t p[1 + ULINK_EVICT_MAX];
	if (!h->nskip)
		return;
	p[0] = seed;
	memcpy(p + 1, h->skip, h->nskip);
	ulink_host_send(h, ULINK_ADDR_GC, ULINK_ADDR_EVICT, p, (uint8_t)(1 + h->nskip));
	delay(h, 2);
}

/* give pin 3 its role on one node. Until this a node leaves the pin alone */
static void enable_line(ulink_host_t *h, ulink_host_node_t *n)
{
	uint8_t need = h->line == ULINK_LINE_IRQ ? ULINK_CAP_IRQ : h->line == ULINK_LINE_SYNC ? ULINK_CAP_SYNC : 0;
	uint8_t mode = n->id.caps & need ? h->line : ULINK_LINE_OFF;
	n->line = ULINK_LINE_OFF;
	if (!runs_app(n))
		return;
	if (ulink_host_query(h, n->addr, ULINK_SYS_LINE, &mode, 1, ULINK_STATUS_LEN) == ULINK_OK) {
		n->line = mode;
		n->flags = ulink_host_payload(h)[0];
		n->damaged_seen = ulink_host_payload(h)[5];
	}
	n->needs_clock = n->line == ULINK_LINE_SYNC;
}

int ulink_host_enumerate(ulink_host_t *h)
{
	ulink_identity_t id, id2;
	bool released = false;

	for (uint8_t i = 0; i < h->max_nodes; i++)
		h->nodes[i].present = false;

	/* 1. nodes that kept an assigned address; split any pair that shares one */
	evict(h, 0);
	for (uint8_t a = ULINK_ADDR_ASSIGNED_FIRST; a <= ULINK_ADDR_ASSIGNED_LAST; a++) {
		if (skipped(h, a))
			continue;
		int r = ulink_host_identify(h, a, &id);
		if (r == ULINK_E_BUS)
			continue;
		if (r == 0 && add_node(h, a, &id) >= 0)
			continue;
		ulink_host_send(h, a, ULINK_ADDR_RELEASE, NULL, 0);
		released = true;
	}
	if (released)
		delay(h, 2);

	/* 2. dynamic pool: assign clean ones, re-roll collisions */
	for (uint8_t round = 0; round < ENUM_ROUNDS; round++) {
		bool again = false;
		if (round || released)
			evict(h, round); /* a re-roll may have landed on a skipped address */
		for (uint8_t i = 0; i < ULINK_DYN_POOL_SIZE; i++) {
			uint8_t a = ulink_dyn_addr_at(i);
			if (skipped(h, a))
				continue;
			int r = ulink_host_identify(h, a, &id);
			if (r == ULINK_E_BUS)
				continue;
			if (r == 0) {
				uint8_t na = alloc_addr(h);
				if (!na || slot_for(h, id.uid) < 0)
					return ULINK_E_STATE; /* table or address space full */
				uint8_t p[ULINK_UID_LEN + 1];
				memcpy(p, id.uid, ULINK_UID_LEN);
				p[ULINK_UID_LEN] = na;
				ulink_host_send(h, a, ULINK_ADDR_ASSIGN, p, sizeof(p));
				delay(h, 1);
				if (ulink_host_identify(h, na, &id2) == 0 && memcmp(id.uid, id2.uid, ULINK_UID_LEN) == 0) {
					add_node(h, na, &id2);
					continue;
				}
				/* a merged frame that passed PEC by chance names no real UID: fall through and re-roll */
			}
			uint8_t seed = (uint8_t)(round + 1);
			ulink_host_send(h, a, ULINK_ADDR_REROLL, &seed, 1);
			again = true;
		}
		if (!again)
			break;
		delay(h, 2);
	}

	int count = 0;
	for (uint8_t i = 0; i < h->max_nodes; i++)
		if (h->nodes[i].present) {
			enable_line(h, &h->nodes[i]);
			count++;
		}
	return count;
}

int ulink_host_find_uid(ulink_host_t *h, const uint8_t uid[ULINK_UID_LEN], uint8_t *addr)
{
	ulink_identity_t id;
	for (uint8_t a = ULINK_ADDR_ASSIGNED_FIRST; a <= 0x67; a++) {
		if ((!ulink_is_assigned_addr(a) && !ulink_is_dyn_addr(a)) || skipped(h, a))
			continue;
		if (ulink_host_identify(h, a, &id) == 0 && memcmp(id.uid, uid, ULINK_UID_LEN) == 0) {
			*addr = a;
			return 0;
		}
	}
	return ULINK_E_STATE;
}

static int result_to_err(int r)
{
	return r < 0 ? r : (r == ULINK_OK ? 0 : r);
}

int ulink_host_desc(ulink_host_t *h, uint8_t node, uint8_t group, ulink_desc_t *d)
{
	ulink_host_node_t *n = node_at(h, node);
	if (!n)
		return ULINK_E_ARG;
	int r = ulink_host_query(h, n->addr, ULINK_PARAM_DESC, &group, 1, ULINK_DESC_LEN);
	if (r != ULINK_OK)
		return result_to_err(r);
	if (h->resp_len != ULINK_DESC_LEN)
		return ULINK_E_PROTO;
	ulink_desc_decode(d, ulink_host_payload(h));
	return 0;
}

int ulink_host_get(ulink_host_t *h, uint8_t node, uint8_t id, uint16_t *values, uint8_t count)
{
	ulink_host_node_t *n = node_at(h, node);
	if (!n || count == 0 || count > ULINK_GET_MAX)
		return ULINK_E_ARG;
	uint8_t p[2] = { id, count };
	int r = ulink_host_query(h, n->addr, ULINK_PARAM_GET, p, 2, (uint8_t)(count * 2));
	if (r != ULINK_OK)
		return result_to_err(r);
	if (h->resp_len != count * 2)
		return ULINK_E_PROTO;
	for (uint8_t i = 0; i < count; i++)
		values[i] = ulink_get16(ulink_host_payload(h) + 2 * i);
	return 0;
}

static uint8_t set_payload(uint8_t *p, uint8_t id, const uint16_t *values, uint8_t count)
{
	p[0] = id;
	for (uint8_t i = 0; i < count; i++)
		ulink_put16(p + 1 + 2 * i, values[i]);
	return (uint8_t)(1 + 2 * count);
}

int ulink_host_set(ulink_host_t *h, uint8_t node, uint8_t id, const uint16_t *values, uint8_t count)
{
	ulink_host_node_t *n = node_at(h, node);
	uint8_t p[1 + ULINK_SET_MAX * 2];
	if (!n || count == 0 || count > ULINK_SET_MAX)
		return ULINK_E_ARG;
	return ulink_host_send(h, n->addr, ULINK_PARAM_SET, p, set_payload(p, id, values, count));
}

int ulink_host_set_checked(ulink_host_t *h, uint8_t node, uint8_t id, const uint16_t *values, uint8_t count)
{
	ulink_host_node_t *n = node_at(h, node);
	uint8_t p[1 + ULINK_SET_MAX * 2];
	if (!n || count == 0 || count > ULINK_SET_MAX)
		return ULINK_E_ARG;
	return result_to_err(ulink_host_query(h, n->addr, ULINK_PARAM_SET, p, set_payload(p, id, values, count),
	                                      ULINK_STATUS_LEN));
}

static int send_mask(ulink_host_t *h, uint8_t node, uint8_t cmd, uint8_t id, uint16_t mask, const uint16_t *values)
{
	ulink_host_node_t *n = node_at(h, node);
	uint8_t p[3 + ULINK_MASK_MAX * 2];
	uint8_t len = 3;
	if (!n || mask == 0)
		return ULINK_E_ARG;
	p[0] = id;
	ulink_put16(p + 1, mask);
	for (uint8_t i = 0; i < ULINK_MASK_MAX; i++)
		if ((mask >> i) & 1) {
			ulink_put16(p + len, *values++);
			len = (uint8_t)(len + 2);
		}
	return ulink_host_send(h, n->addr, cmd, p, len);
}

int ulink_host_set_mask(ulink_host_t *h, uint8_t node, uint8_t id, uint16_t mask, const uint16_t *values)
{
	return send_mask(h, node, ULINK_PARAM_SET_MASK, id, mask, values);
}

int ulink_host_stage(ulink_host_t *h, uint8_t node, uint8_t id, uint16_t mask, const uint16_t *values)
{
	ulink_host_node_t *n = node_at(h, node);
	bool sync = n && n->line == ULINK_LINE_SYNC;
	return send_mask(h, node, sync ? ULINK_PARAM_STAGE : ULINK_PARAM_SET_MASK, id, mask, values);
}

int ulink_host_clock_node(ulink_host_t *h, uint8_t node, bool running, uint16_t ppqn, uint32_t next_tick)
{
	ulink_host_node_t *n = node_at(h, node);
	uint8_t p[ULINK_CLOCK_LEN];
	if (!n)
		return ULINK_E_ARG;
	p[0] = running;
	ulink_put16(p + 1, ppqn);
	ulink_put32(p + 3, next_tick);
	int r = result_to_err(ulink_host_query(h, n->addr, ULINK_CLOCK_SET, p, sizeof(p), ULINK_STATUS_LEN));
	n->needs_clock = r != 0;
	return r;
}

int ulink_host_clock(ulink_host_t *h, bool running, uint16_t ppqn, uint32_t next_tick)
{
	int err = 0;
	for (uint8_t i = 0; i < h->max_nodes; i++) {
		if (!h->nodes[i].present || h->nodes[i].line != ULINK_LINE_SYNC)
			continue;
		int r = ulink_host_clock_node(h, i, running, ppqn, next_tick);
		if (r && !err)
			err = r;
	}
	return err;
}

int ulink_host_notify(ulink_host_t *h, uint8_t node, uint8_t id, uint8_t count, bool on)
{
	ulink_host_node_t *n = node_at(h, node);
	if (!n)
		return ULINK_E_ARG;
	uint8_t p[3] = { id, count, (uint8_t)(on ? 1 : 0) };
	return result_to_err(ulink_host_query(h, n->addr, ULINK_PARAM_NOTIFY, p, 3, ULINK_STATUS_LEN));
}

static int status_at(ulink_host_t *h, uint8_t addr, uint8_t *status)
{
	int r = ulink_host_query(h, addr, ULINK_SYS_STATUS, NULL, 0, ULINK_STATUS_LEN);
	if (r < 0)
		return r;
	if (h->resp_len != ULINK_STATUS_LEN)
		return ULINK_E_PROTO;
	memcpy(status, ulink_host_payload(h), ULINK_STATUS_LEN);
	return 0;
}

int ulink_host_status(ulink_host_t *h, uint8_t node, uint8_t *status)
{
	ulink_host_node_t *n = node_at(h, node);
	return n ? status_at(h, n->addr, status) : ULINK_E_ARG;
}

static int read_events(ulink_host_t *h, uint8_t node, uint8_t batch)
{
	ulink_host_node_t *n = node_at(h, node);
	if (!n)
		return ULINK_E_ARG;
	uint8_t p[2] = { batch, n->ack_seq };
	int r = ulink_host_query(h, n->addr, ULINK_EVENT_READ, p, 2,
	                         (uint8_t)(ULINK_EVENT_HDR_LEN + batch * ULINK_EVENT_LEN));
	uint32_t t_read = h->hal->micros ? h->hal->micros(h->ctx) : 0;
	n->t_poll = t_read;
	n->retry = r < 0;
	n->more = false;
	if (r != ULINK_OK) {
		if (n->errors < 255)
			n->errors++;
		return r < 0 ? r : ULINK_E_PROTO;
	}
	const uint8_t *pl = ulink_host_payload(h);
	uint8_t count = pl[3];
	if (count > batch || h->resp_len != ULINK_EVENT_HDR_LEN + count * ULINK_EVENT_LEN)
		return ULINK_E_PROTO;
	if (count)
		n->ack_seq = pl[0];
	n->more = count == batch;
	uint16_t now = ulink_get16(pl + 1);
	/* the callback may query the bus, which reuses h->resp: dispatch from a copy */
	uint8_t ev[ULINK_EVENT_READ_MAX * ULINK_EVENT_LEN];
	memcpy(ev, pl + ULINK_EVENT_HDR_LEN, (size_t)count * ULINK_EVENT_LEN);
	const uint8_t *e = ev;
	for (uint8_t i = 0; i < count; i++, e += ULINK_EVENT_LEN) {
		uint16_t age = (uint16_t)(now - ulink_get16(e + 3));
		if (h->on_event)
			h->on_event(h->user, node, e[0], ulink_get16(e + 1), t_read - (uint32_t)age * ULINK_TICK_US);
	}
	return count;
}

static uint8_t full_batch(const ulink_host_t *h)
{
	return h->event_batch == 0 || h->event_batch > ULINK_EVENT_READ_MAX ? ULINK_EVENT_READ_MAX : h->event_batch;
}

int ulink_host_read_events(ulink_host_t *h, uint8_t node)
{
	return read_events(h, node, full_batch(h));
}

static bool irq_port(const ulink_host_t *h)
{
	return h->line == ULINK_LINE_IRQ && h->hal->irq_asserted;
}

static bool has_inputs(const ulink_host_node_t *n)
{
	return n->present && runs_app(n) && (n->id.caps & ULINK_CAP_IRQ);
}

/* the read itself; *ran tells a read with no events from having nothing to read */
static int service_step(ulink_host_t *h, bool *ran)
{
	bool irq = irq_port(h);
	bool low = irq && h->hal->irq_asserted(h->ctx);
	uint32_t now = h->hal->micros ? h->hal->micros(h->ctx) : 0;
	*ran = false;
	for (uint8_t k = 0; k < h->max_nodes; k++) {
		uint8_t i = (uint8_t)((h->next + k) % h->max_nodes);
		ulink_host_node_t *n = &h->nodes[i];
		if (!has_inputs(n))
			continue;
		if (!n->retry && (irq ? !low : !n->more && h->hal->micros && now - n->t_poll < h->poll_us))
			continue;
		/* a poll that will likely find nothing is kept short; a backlog is read in full batches */
		int r = read_events(h, i, irq || n->more ? full_batch(h) : 1);
		h->next = (uint8_t)(n->more ? i : (i + 1) % h->max_nodes);
		*ran = true;
		return r;
	}
	return 0;
}

int ulink_host_service_one(ulink_host_t *h)
{
	bool ran;
	return service_step(h, &ran);
}

int ulink_host_service(ulink_host_t *h)
{
	unsigned inputs = 0, empty = 0;
	int total = 0;
	bool ran = true;
	for (uint8_t i = 0; i < h->max_nodes; i++)
		inputs += has_inputs(&h->nodes[i]);
	/* a whole pass without events and IRQ still low: another bus is holding a shared line */
	for (unsigned left = inputs * h->irq_rounds; left && empty < inputs; left--) {
		int r = service_step(h, &ran);
		if (!ran)
			break;
		if (r > 0) {
			total += r;
			empty = 0;
		} else {
			empty++;
		}
	}
	return total;
}

int ulink_host_check(ulink_host_t *h)
{
	uint8_t st[ULINK_STATUS_LEN];
	for (uint8_t k = 0; k < h->max_nodes; k++) {
		uint8_t i = (uint8_t)((h->check_next + k) % h->max_nodes);
		ulink_host_node_t *n = &h->nodes[i];
		if (!n->present)
			continue;
		h->check_next = (uint8_t)((i + 1) % h->max_nodes);
		if (status_at(h, n->addr, st) < 0) {
			if (n->errors < 255)
				n->errors++;
			if (n->fails < 255)
				n->fails++;
			return i;
		}
		n->fails = 0;
		n->flags = st[0];
		if (!runs_app(n))
			return i;
		if (!(st[0] & ULINK_F_LINE)) {
			/* it restarted, or the last try to tell it got lost */
			n->ack_seq = 0;
			n->restarted = true;
			enable_line(h, n);
		} else if (st[5] != n->damaged_seen) {
			n->damaged_seen = st[5];
			n->damaged = true;
		}
		return i;
	}
	return ULINK_E_STATE;
}

/* ---- firmware update ---- */

/* wait until a BOOT op finishes; returns its result code or ULINK_E_TIMEOUT */
static int wait_op(ulink_host_t *h, uint8_t addr, uint8_t cmd, uint32_t poll_ms, uint32_t timeout_ms)
{
	uint8_t st[ULINK_STATUS_LEN];
	for (uint32_t waited = 0; waited <= timeout_ms; waited += poll_ms) {
		delay(h, poll_ms);
		/* a node busy programming flash may stall the bus: errors just mean "not yet" */
		if (status_at(h, addr, st) != 0 || (st[0] & ULINK_F_BUSY))
			continue;
		if (st[2] == cmd)
			return st[3];
	}
	return ULINK_E_TIMEOUT;
}

/* query a BOOT command whose effect is deferred; returns its final result code */
static int boot_op(ulink_host_t *h, uint8_t addr, uint8_t cmd, const uint8_t *p, uint8_t len,
                   uint32_t poll_ms, uint32_t timeout_ms)
{
	for (uint8_t attempt = 0; attempt < 4; attempt++) {
		int r = ulink_host_query(h, addr, cmd, p, len, ULINK_STATUS_LEN);
		if (r < 0)
			return r;
		if (r == ULINK_BUSY) { /* rejected: a previous op is still running */
			wait_op(h, addr, cmd, poll_ms, timeout_ms);
			continue;
		}
		if (r != ULINK_OK)
			return r;
		if (!(ulink_host_payload(h)[0] & ULINK_F_BUSY))
			return ULINK_OK; /* accepted and already done (e.g. a chunk inside a page) */
		return wait_op(h, addr, cmd, poll_ms, timeout_ms);
	}
	return ULINK_E_TIMEOUT;
}

static int locate(ulink_host_t *h, ulink_host_node_t *n, bool want_boot)
{
	ulink_identity_t id;
	for (uint8_t tries = 0; tries < 10; tries++) {
		uint8_t a = n->addr;
		if ((ulink_host_identify(h, a, &id) == 0 && memcmp(id.uid, n->id.uid, ULINK_UID_LEN) == 0) ||
		    (ulink_host_find_uid(h, n->id.uid, &a) == 0 && ulink_host_identify(h, a, &id) == 0)) {
			if (!!(id.flags & ULINK_F_BOOTLOADER) == want_boot) {
				n->addr = a;
				n->id = id;
				return 0;
			}
		}
		delay(h, 20);
	}
	return ULINK_E_TIMEOUT;
}

int ulink_host_flash(ulink_host_t *h, uint8_t node, const uint8_t header[ULINK_HEADER_LEN],
                     ulink_image_read_t read, void *src, ulink_progress_cb_t progress, void *user)
{
	ulink_host_node_t *n = node < h->max_nodes && h->nodes[node].present ? &h->nodes[node] : NULL;
	ulink_image_header_t hdr;
	ulink_boot_info_t info;
	uint8_t buf[4 + ULINK_BOOT_CHUNK];
	int r;

	if (!n || !ulink_header_decode(&hdr, header))
		return ULINK_E_ARG;
	if (hdr.vendor != n->id.vendor || hdr.module_type != n->id.module_type ||
	    (hdr.hw_rev != ULINK_HW_REV_ANY && hdr.hw_rev != n->id.hw_rev))
		return ULINK_E_STATE; /* image is for another board */

	if (!(n->id.flags & ULINK_F_BOOTLOADER)) {
		uint8_t key[2];
		ulink_put16(key, ULINK_KEY_BOOT);
		ulink_host_send(h, n->addr, ULINK_SYS_ENTER_BOOT, key, 2);
		delay(h, 50);
		if ((r = locate(h, n, true)) != 0)
			return r;
	}

	r = ulink_host_query(h, n->addr, ULINK_BOOT_INFO, NULL, 0, ULINK_BOOT_INFO_LEN);
	if (r != ULINK_OK || h->resp_len != ULINK_BOOT_INFO_LEN)
		return r < 0 ? r : ULINK_E_PROTO;
	ulink_boot_info_decode(&info, ulink_host_payload(h));
	if (hdr.size > info.image_max)
		return ULINK_E_ARG;
	uint32_t poll = info.t_page_ms ? info.t_page_ms : 1;
	uint32_t timeout = 100 + 4u * info.t_page_ms * (1 + info.image_max / (info.page ? info.page : 1));

	ulink_put16(buf, ULINK_KEY_BOOT);
	if ((r = boot_op(h, n->addr, ULINK_BOOT_BEGIN, buf, 2, poll, timeout)) != ULINK_OK)
		return r;

	for (uint32_t off = 0; off < hdr.size; off += ULINK_BOOT_CHUNK) {
		uint32_t len = hdr.size - off < ULINK_BOOT_CHUNK ? hdr.size - off : ULINK_BOOT_CHUNK;
		ulink_put32(buf, off);
		if (read(src, off, buf + 4, len) != 0)
			return ULINK_E_ARG;
		if ((r = boot_op(h, n->addr, ULINK_BOOT_WRITE, buf, (uint8_t)(4 + len), poll, 20 * poll + 100)) != ULINK_OK)
			return r;
		if (progress)
			progress(user, off + len, hdr.size);
	}

	r = boot_op(h, n->addr, ULINK_BOOT_COMMIT, header, ULINK_HEADER_LEN, poll, timeout);
	if (r != ULINK_OK && r != ULINK_DENIED) /* DENIED: a retried COMMIT after success; checked below */
		return r;

	ulink_host_send(h, n->addr, ULINK_BOOT_RUN, NULL, 0);
	delay(h, 100);
	if ((r = locate(h, n, false)) != 0)
		return r;
	if (n->id.fw_major != hdr.fw_major || n->id.fw_minor != hdr.fw_minor || n->id.fw_patch != hdr.fw_patch)
		return ULINK_E_STATE;
	n->ack_seq = 0;
	enable_line(h, n);
	return 0;
}
