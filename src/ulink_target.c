/*
 * uLink — target core (see ulink_target.h)
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "ulink_target.h"
#include <string.h>

void ulink_target_init(ulink_target_t *t, const ulink_target_hal_t *hal, void *ctx,
                       const ulink_identity_t *id, uint8_t persisted_addr, bool is_boot)
{
	memset(t, 0, sizeof(*t));
	t->hal = hal;
	t->ctx = ctx;
	t->id = *id;
	t->id.proto = ULINK_PROTO_VERSION;
	t->is_boot = is_boot;
	if (ulink_is_assigned_addr(persisted_addr)) {
		t->addr = persisted_addr;
		t->assigned = true;
	} else {
		t->addr = ulink_dyn_addr(t->id.uid, 0);
	}
	if (hal && hal->set_address)
		hal->set_address(ctx, t->addr);
	ulink_target_reply_status(t, ULINK_OK, ULINK_SYS_STATUS);
}

uint8_t ulink_target_flags(const ulink_target_t *t)
{
	uint8_t f = 0;
	if (t->evt_count) f |= ULINK_F_EVT_PENDING;
	if (t->is_boot) f |= ULINK_F_BOOTLOADER;
	if (t->assigned) f |= ULINK_F_ASSIGNED;
	if (t->app_valid) f |= ULINK_F_APP_VALID;
	if (t->busy) f |= ULINK_F_BUSY;
	if (t->outputs_off) f |= ULINK_F_OUTPUTS_OFF;
	if (t->line_known) f |= ULINK_F_LINE;
	return f;
}

static uint8_t parse(const ulink_target_t *t, bool gc, const uint8_t *buf, uint8_t n, ulink_req_t *req)
{
	req->gc = gc;
	req->cmd = n ? buf[0] : ULINK_SYS_STATUS;
	req->len = 0;
	req->p = NULL;
	if (n < ULINK_REQ_OVERHEAD)
		return ULINK_BAD_LEN;
	uint8_t len = buf[1];
	if (len > ULINK_MAX_PAYLOAD || n != (uint8_t)(len + ULINK_REQ_OVERHEAD))
		return ULINK_BAD_LEN;
	uint8_t a = (uint8_t)(gc ? 0 : t->addr << 1);
	uint8_t pec = ulink_crc8(ulink_crc8(0, &a, 1), buf, (size_t)len + 2);
	if (pec != buf[len + 2])
		return ULINK_BAD_PEC;
	req->len = len;
	req->p = buf + 2;
	return ULINK_OK;
}

uint8_t ulink_target_parse(ulink_target_t *t, bool gc, const uint8_t *buf, uint8_t n, ulink_req_t *req)
{
	uint8_t r = parse(t, gc, buf, n, req);
	if (r != ULINK_OK)
		t->damaged++; /* most writes read no answer: this is how the host finds out */
	return r;
}

void ulink_target_reply(ulink_target_t *t, uint8_t result, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
	uint8_t a = (uint8_t)((t->addr << 1) | 1);
	t->resp[0] = result;
	t->resp[1] = cmd;
	t->resp[2] = len;
	if (len && payload != t->resp + 3)
		memcpy(t->resp + 3, payload, len);
	t->resp[3 + len] = ulink_crc8(ulink_crc8(0, &a, 1), t->resp, (size_t)len + 3);
	t->resp_len = (uint8_t)(len + ULINK_RESP_OVERHEAD);
}

void ulink_target_reply_status(ulink_target_t *t, uint8_t result, uint8_t cmd)
{
	uint8_t s[ULINK_STATUS_LEN];
	s[0] = ulink_target_flags(t);
	s[1] = t->evt_count;
	s[2] = t->last_cmd;
	s[3] = t->last_result;
	s[4] = t->drops;
	s[5] = t->damaged;
	ulink_target_reply(t, result, cmd, s, ULINK_STATUS_LEN);
}

void ulink_target_finish(ulink_target_t *t, uint8_t cmd, uint8_t result, bool replied)
{
	/* a STATUS poll must not hide the outcome of the command it is polling for */
	if (cmd != ULINK_SYS_STATUS || result != ULINK_OK) {
		t->last_cmd = cmd;
		t->last_result = result;
	}
	if (!replied)
		ulink_target_reply_status(t, result, cmd);
}

/* move off an address the host has to leave alone (another chip lives there) */
static void evict(ulink_target_t *t, const ulink_req_t *req)
{
	uint8_t n = req->len ? (uint8_t)(req->len - 1) : 0;
	const uint8_t *skip = req->p + 1;
	if (n == 0 || n > ULINK_EVICT_MAX || !memchr(skip, t->addr, n))
		return;
	for (unsigned i = 0; i < 256; i++) {
		uint8_t seed = (uint8_t)(req->p[0] + i);
		uint8_t a = ulink_dyn_addr(t->id.uid, seed);
		if (memchr(skip, a, n))
			continue;
		t->seed = seed;
		t->assigned = false;
		t->pending_persist = true;
		t->pending_addr = a;
		return;
	}
}

bool ulink_target_handle_common(ulink_target_t *t, const ulink_req_t *req, uint8_t *result, bool *replied)
{
	const uint8_t *p = req->p;
	*replied = false;
	*result = ULINK_OK;

	if (req->gc) {
		if (req->cmd != ULINK_ADDR_EVICT)
			return false;
		evict(t, req);
		return true;
	}

	switch (req->cmd) {
	case ULINK_SYS_STATUS:
		ulink_target_reply_status(t, ULINK_OK, ULINK_SYS_STATUS);
		*replied = true;
		return true;

	case ULINK_SYS_IDENTIFY: {
		uint8_t out[ULINK_IDENTIFY_LEN];
		t->id.flags = ulink_target_flags(t);
		ulink_identity_encode(&t->id, out);
		ulink_target_reply(t, ULINK_OK, req->cmd, out, ULINK_IDENTIFY_LEN);
		*replied = true;
		return true;
	}

	case ULINK_SYS_RESET:
	case ULINK_SYS_ENTER_BOOT: {
		uint16_t key = req->cmd == ULINK_SYS_RESET ? ULINK_KEY_RESET : ULINK_KEY_BOOT;
		if (req->len != 2)
			*result = ULINK_BAD_LEN;
		else if (ulink_get16(p) != key)
			*result = ULINK_DENIED;
		else if (!(req->cmd == ULINK_SYS_ENTER_BOOT && t->is_boot))
			t->pending_reset = req->cmd == ULINK_SYS_RESET ? ULINK_RESET_APP : ULINK_RESET_BOOT;
		return true;
	}

	case ULINK_ADDR_RELEASE:
	case ULINK_ADDR_REROLL:
		if (req->len != (req->cmd == ULINK_ADDR_REROLL ? 1 : 0)) {
			*result = ULINK_BAD_LEN;
			return true;
		}
		t->seed = req->cmd == ULINK_ADDR_REROLL ? p[0] : 0;
		t->assigned = false;
		t->pending_persist = true;
		t->pending_addr = ulink_dyn_addr(t->id.uid, t->seed);
		return true;

	case ULINK_ADDR_ASSIGN:
		if (req->len != ULINK_UID_LEN + 1)
			*result = ULINK_BAD_LEN;
		else if (memcmp(p, t->id.uid, ULINK_UID_LEN) != 0)
			*result = ULINK_DENIED; /* addressed to the other node sharing this address */
		else if (!ulink_is_assigned_addr(p[ULINK_UID_LEN]))
			*result = ULINK_BAD_ARG;
		else {
			t->assigned = true;
			t->pending_persist = true;
			t->pending_addr = p[ULINK_UID_LEN];
		}
		return true;

	default:
		return false;
	}
}

void ulink_target_poll(ulink_target_t *t)
{
	uint8_t a = t->pending_addr;
	if (a) {
		t->pending_addr = 0;
		t->addr = a;
		if (t->hal && t->hal->set_address)
			t->hal->set_address(t->ctx, a);
		/* the prepared response PEC covers the address: rebuild it */
		ulink_target_reply_status(t, t->last_result, t->last_cmd);
	}
	if (t->pending_persist) {
		t->pending_persist = false;
		if (t->hal && t->hal->persist_address)
			t->hal->persist_address(t->ctx, t->assigned ? t->addr : 0);
	}
	uint8_t r = t->pending_reset;
	if (r) {
		t->pending_reset = ULINK_RESET_NONE;
		if (t->hal && t->hal->reset)
			t->hal->reset(t->ctx, r == ULINK_RESET_BOOT);
	}
}
