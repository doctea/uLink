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
	memset(nodes, 0, sizeof(*nodes) * max_nodes);
}

void ulink_host_on_event(ulink_host_t *h, ulink_event_cb_t cb, void *user)
{
	h->on_event = cb;
	h->user = user;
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

static ulink_host_node_t *node_at(ulink_host_t *h, uint8_t node)
{
	return node < h->max_nodes && h->nodes[node].present ? &h->nodes[node] : NULL;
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
		if (!addr_used(h, a))
			return a;
	return 0;
}

int ulink_host_enumerate(ulink_host_t *h)
{
	ulink_identity_t id, id2;
	bool released = false;

	for (uint8_t i = 0; i < h->max_nodes; i++)
		h->nodes[i].present = false;

	/* 1. nodes that kept an assigned address; split any pair that shares one */
	for (uint8_t a = ULINK_ADDR_ASSIGNED_FIRST; a <= ULINK_ADDR_ASSIGNED_LAST; a++) {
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
		for (uint8_t i = 0; i < ULINK_DYN_POOL_SIZE; i++) {
			uint8_t a = ulink_dyn_addr_at(i);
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
		count += h->nodes[i].present;
	return count;
}

int ulink_host_find_uid(ulink_host_t *h, const uint8_t uid[ULINK_UID_LEN], uint8_t *addr)
{
	ulink_identity_t id;
	for (uint8_t a = ULINK_ADDR_ASSIGNED_FIRST; a <= 0x67; a++) {
		if (!ulink_is_assigned_addr(a) && !ulink_is_dyn_addr(a))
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

int ulink_host_read_events(ulink_host_t *h, uint8_t node)
{
	ulink_host_node_t *n = node_at(h, node);
	if (!n)
		return ULINK_E_ARG;
	uint8_t batch = h->event_batch;
	if (batch == 0 || batch > ULINK_EVENT_READ_MAX)
		batch = ULINK_EVENT_READ_MAX;
	uint8_t p[2] = { batch, n->ack_seq };
	int r = ulink_host_query(h, n->addr, ULINK_EVENT_READ, p, 2,
	                         (uint8_t)(ULINK_EVENT_HDR_LEN + batch * ULINK_EVENT_LEN));
	uint32_t t_read = h->hal->micros ? h->hal->micros(h->ctx) : 0;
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

int ulink_host_service(ulink_host_t *h)
{
	int total = 0;
	if (!h->hal->irq_asserted) {
		for (uint8_t i = 0; i < h->max_nodes; i++)
			if (h->nodes[i].present) {
				int r = ulink_host_read_events(h, i);
				if (r > 0)
					total += r;
			}
		return total;
	}
	for (uint8_t round = 0; round < h->irq_rounds && h->hal->irq_asserted(h->ctx); round++)
		for (uint8_t i = 0; i < h->max_nodes; i++)
			if (h->nodes[i].present && (h->nodes[i].id.caps & ULINK_CAP_IRQ)) {
				int r = ulink_host_read_events(h, i);
				if (r > 0)
					total += r;
			}
	return total;
}

int ulink_host_latch(ulink_host_t *h, uint8_t group)
{
	return ulink_host_send(h, ULINK_ADDR_GC, ULINK_SYNC_LATCH, &group, 1);
}

int ulink_host_transport(ulink_host_t *h, uint8_t state)
{
	return ulink_host_send(h, ULINK_ADDR_GC, ULINK_SYNC_TRANSPORT, &state, 1);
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
	ulink_host_node_t *n = node_at(h, node);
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
	return 0;
}
