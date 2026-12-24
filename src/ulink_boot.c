/*
 * uLink — bootloader core (see ulink_boot.h)
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "ulink_boot.h"
#include <string.h>

uint32_t ulink_boot_image_base(const ulink_boot_t *b)
{
	return b->cfg.app_base + b->hdr_area;
}

static bool header_matches(const ulink_boot_t *b, const ulink_image_header_t *h)
{
	return h->vendor == b->t.id.vendor && h->module_type == b->t.id.module_type &&
	       (h->hw_rev == ULINK_HW_REV_ANY || h->hw_rev == b->t.id.hw_rev) &&
	       h->size > 0 && h->size <= b->cfg.image_max;
}

static bool read_header(ulink_boot_t *b, ulink_image_header_t *h)
{
	uint8_t raw[ULINK_HEADER_LEN];
	b->flash->read(b->t.ctx, b->cfg.app_base, raw, ULINK_HEADER_LEN);
	return ulink_header_decode(h, raw) && header_matches(b, h);
}

static void refresh_identity(ulink_boot_t *b)
{
	ulink_image_header_t h;
	b->t.app_valid = read_header(b, &h);
	if (b->t.app_valid) {
		b->t.id.fw_major = h.fw_major;
		b->t.id.fw_minor = h.fw_minor;
		b->t.id.fw_patch = h.fw_patch;
	} else {
		b->t.id.fw_major = b->t.id.fw_minor = b->t.id.fw_patch = 0;
	}
}

bool ulink_boot_app_valid(ulink_boot_t *b)
{
	refresh_identity(b);
	return b->t.app_valid;
}

bool ulink_boot_init(ulink_boot_t *b, const ulink_target_hal_t *hal, void *ctx, const ulink_identity_t *id,
                     uint8_t persisted_addr, const ulink_flash_hal_t *flash, const ulink_boot_cfg_t *cfg)
{
	ulink_identity_t ident = *id;
	memset(b, 0, sizeof(*b));
	if (cfg->page == 0 || cfg->page > ULINK_BOOT_MAX_PAGE || cfg->page % ULINK_BOOT_CHUNK ||
	    cfg->app_base % cfg->page)
		return false;
	ident.groups = 0;
	ident.caps = ULINK_CAP_BOOT;
	b->flash = flash;
	b->cfg = *cfg;
	b->hdr_area = cfg->page > ULINK_HDR_AREA ? cfg->page : ULINK_HDR_AREA;
	ulink_target_init(&b->t, hal, ctx, &ident, persisted_addr, true);
	refresh_identity(b);
	ulink_target_reply_status(&b->t, ULINK_OK, ULINK_SYS_STATUS);
	return true;
}

static uint8_t do_write(ulink_boot_t *b, const ulink_req_t *r)
{
	if (r->len < 5 || r->len > 4 + ULINK_BOOT_CHUNK)
		return ULINK_BAD_LEN;
	if (!b->begun)
		return ULINK_DENIED;
	uint32_t off = ulink_get32(r->p);
	uint32_t n = (uint32_t)r->len - 4;
	uint32_t in_page = off % b->cfg.page;
	if (b->last_len && off == b->last_off && n == b->last_len &&
	    memcmp(b->pagebuf + in_page, r->p + 4, n) == 0)
		return ULINK_OK; /* host retried a chunk whose response it lost */
	if (off != b->next_off || off + n > b->cfg.image_max || in_page + n > b->cfg.page)
		return ULINK_BAD_ARG;
	if (in_page == 0) {
		memset(b->pagebuf, 0xFF, b->cfg.page);
		b->page_off = off;
	}
	memcpy(b->pagebuf + in_page, r->p + 4, n);
	b->next_off = off + n;
	b->last_off = off;
	b->last_len = (uint8_t)n;
	if (in_page + n == b->cfg.page) {
		/* accepted; the outcome arrives in STATUS once BUSY clears */
		b->t.busy = 1;
		b->op_cmd = r->cmd;
		b->op = ULINK_BOOT_OP_PROGRAM;
	}
	return ULINK_OK;
}

void ulink_boot_on_receive(ulink_boot_t *b, bool gc, const uint8_t *buf, uint8_t len)
{
	ulink_req_t r;
	if (len == 0)
		return; /* address-only probe */
	uint8_t result = ulink_target_parse(&b->t, gc, buf, len, &r);
	bool replied = false;
	if (gc) {
		if (result == ULINK_OK)
			ulink_target_handle_common(&b->t, &r, &result, &replied); /* EVICT */
		return;
	}

	if (result == ULINK_OK && !ulink_target_handle_common(&b->t, &r, &result, &replied)) {
		if (b->t.busy && ULINK_SVC(r.cmd) == ULINK_SVC_BOOT && r.cmd != ULINK_BOOT_INFO) {
			result = ULINK_BUSY; /* rejected: resend once BUSY clears */
		} else switch (r.cmd) {
		case ULINK_BOOT_INFO: {
			ulink_boot_info_t i = { ULINK_BOOT_VERSION, b->cfg.page, b->cfg.app_base, b->cfg.image_max, b->cfg.t_page_ms };
			uint8_t out[ULINK_BOOT_INFO_LEN];
			ulink_boot_info_encode(&i, out);
			ulink_target_reply(&b->t, ULINK_OK, r.cmd, out, ULINK_BOOT_INFO_LEN);
			replied = true;
			break;
		}
		case ULINK_BOOT_BEGIN:
			if (r.len != 2)
				result = ULINK_BAD_LEN;
			else if (ulink_get16(r.p) != ULINK_KEY_BOOT)
				result = ULINK_DENIED;
			else {
				b->t.busy = 1;
				b->op_cmd = r.cmd;
				b->op = ULINK_BOOT_OP_BEGIN;
			}
			break;
		case ULINK_BOOT_WRITE:
			result = do_write(b, &r);
			break;
		case ULINK_BOOT_COMMIT:
			if (r.len != ULINK_HEADER_LEN)
				result = ULINK_BAD_LEN;
			else if (!b->begun)
				result = ULINK_DENIED;
			else {
				memcpy(b->hdr, r.p, ULINK_HEADER_LEN);
				b->t.busy = 1;
				b->op_cmd = r.cmd;
				b->op = ULINK_BOOT_OP_COMMIT;
			}
			break;
		case ULINK_BOOT_RUN:
			if (r.len != 0)
				result = ULINK_BAD_LEN;
			else if (!b->t.app_valid)
				result = ULINK_DENIED;
			else
				b->t.pending_reset = ULINK_RESET_APP;
			break;
		default:
			result = ULINK_BAD_CMD;
			break;
		}
	}
	ulink_target_finish(&b->t, r.cmd, result, replied);
}

uint8_t ulink_boot_response(ulink_boot_t *b, const uint8_t **buf)
{
	*buf = b->t.resp;
	return b->t.resp_len;
}

static uint8_t program_page(ulink_boot_t *b)
{
	uint32_t addr = ulink_boot_image_base(b) + b->page_off;
	if (b->flash->erase_page(b->t.ctx, addr) || b->flash->program(b->t.ctx, addr, b->pagebuf, b->cfg.page))
		return ULINK_FLASH_ERR;
	return ULINK_OK;
}

static uint8_t op_begin(ulink_boot_t *b)
{
	/* invalidate first: from here on an interrupted update keeps the node in the bootloader */
	for (uint32_t a = 0; a < b->hdr_area; a += b->cfg.page)
		if (b->flash->erase_page(b->t.ctx, b->cfg.app_base + a))
			return ULINK_FLASH_ERR;
	b->t.app_valid = false;
	b->begun = true;
	b->next_off = 0;
	b->page_off = 0;
	b->last_len = 0;
	return ULINK_OK;
}

static uint8_t op_commit(ulink_boot_t *b)
{
	ulink_image_header_t h;
	if (!ulink_header_decode(&h, b->hdr) || !header_matches(b, &h) || h.size != b->next_off)
		return ULINK_BAD_IMAGE;
	/* flush a partially filled last page */
	if (b->next_off % b->cfg.page) {
		uint8_t r = program_page(b);
		if (r != ULINK_OK)
			return r;
	}
	uint32_t crc = ULINK_CRC32_INIT;
	uint32_t base = ulink_boot_image_base(b);
	for (uint32_t off = 0; off < h.size; off += b->cfg.page) {
		uint32_t n = h.size - off < b->cfg.page ? h.size - off : b->cfg.page;
		b->flash->read(b->t.ctx, base + off, b->pagebuf, n);
		crc = ulink_crc32_update(crc, b->pagebuf, n);
	}
	if ((crc ^ ULINK_CRC32_INIT) != h.crc32)
		return ULINK_BAD_IMAGE;
	/* header last */
	memset(b->pagebuf, 0xFF, b->cfg.page);
	memcpy(b->pagebuf, b->hdr, ULINK_HEADER_LEN);
	if (b->flash->erase_page(b->t.ctx, b->cfg.app_base) ||
	    b->flash->program(b->t.ctx, b->cfg.app_base, b->pagebuf, b->cfg.page))
		return ULINK_FLASH_ERR;
	b->begun = false;
	refresh_identity(b);
	return b->t.app_valid ? ULINK_OK : ULINK_FLASH_ERR;
}

void ulink_boot_poll(ulink_boot_t *b)
{
	uint8_t op = b->op;
	if (op != ULINK_BOOT_OP_NONE) {
		uint8_t r;
		switch (op) {
		case ULINK_BOOT_OP_BEGIN:   r = op_begin(b); break;
		case ULINK_BOOT_OP_PROGRAM: r = program_page(b); break;
		default:                    r = op_commit(b); break;
		}
		if (r != ULINK_OK && op != ULINK_BOOT_OP_BEGIN)
			b->begun = false; /* a failed write or commit restarts the update from BEGIN */
		ULINK_CRITICAL_BEGIN();
		b->op = ULINK_BOOT_OP_NONE;
		b->t.busy = 0;
		b->t.last_cmd = b->op_cmd;
		b->t.last_result = r;
		ulink_target_reply_status(&b->t, r, b->op_cmd);
		ULINK_CRITICAL_END();
	}
	ulink_target_poll(&b->t);
}
