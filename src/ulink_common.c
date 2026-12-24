/*
 * uLink — CRCs, address pool, codecs.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "ulink.h"
#include <string.h>

uint8_t ulink_crc8(uint8_t crc, const uint8_t *data, size_t len)
{
	while (len--) {
		crc ^= *data++;
		for (uint8_t i = 0; i < 8; i++)
			crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x07 : (crc << 1));
	}
	return crc;
}

/* nibble table: 64 bytes of flash, ~2x faster than bitwise, fits the bootloader */
static const uint32_t crc32_nibble[16] = {
	0x00000000UL, 0x1DB71064UL, 0x3B6E20C8UL, 0x26D930ACUL,
	0x76DC4190UL, 0x6B6B51F4UL, 0x4DB26158UL, 0x5005713CUL,
	0xEDB88320UL, 0xF00F9344UL, 0xD6D6A3E8UL, 0xCB61B38CUL,
	0x9B64C2B0UL, 0x86D3D2D4UL, 0xA00AE278UL, 0xBDBDF21CUL
};

uint32_t ulink_crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
	while (len--) {
		crc ^= *data++;
		crc = (crc >> 4) ^ crc32_nibble[crc & 0x0F];
		crc = (crc >> 4) ^ crc32_nibble[crc & 0x0F];
	}
	return crc;
}

uint32_t ulink_crc32(const uint8_t *data, size_t len)
{
	return ulink_crc32_update(ULINK_CRC32_INIT, data, len) ^ ULINK_CRC32_INIT;
}

/* dynamic pool: 0x40..0x4F, 0x58..0x67 (skips OLED 0x3C/3D, EEPROM 0x50-57, RTC 0x68, mux 0x70-77) */
uint8_t ulink_dyn_addr_at(uint8_t index)
{
	index &= (ULINK_DYN_POOL_SIZE - 1);
	return (uint8_t)(index < 16 ? 0x40 + index : 0x58 + (index - 16));
}

bool ulink_is_dyn_addr(uint8_t addr)
{
	return (addr >= 0x40 && addr <= 0x4F) || (addr >= 0x58 && addr <= 0x67);
}

bool ulink_is_assigned_addr(uint8_t addr)
{
	return addr >= ULINK_ADDR_ASSIGNED_FIRST && addr <= ULINK_ADDR_ASSIGNED_LAST;
}

/*
 * Must be non-linear in the UID: with a CRC, two UIDs whose CRCs match would collide
 * for every seed and a re-roll could never split them. FNV-1a, seed in the basis.
 */
uint8_t ulink_dyn_addr(const uint8_t uid[ULINK_UID_LEN], uint8_t seed)
{
	uint32_t h = 2166136261UL ^ ((uint32_t)seed * 0x9E3779B9UL);
	for (uint8_t i = 0; i < ULINK_UID_LEN; i++) {
		h ^= uid[i];
		h *= 16777619UL;
	}
	h ^= h >> 16;
	h ^= h >> 8;
	return ulink_dyn_addr_at((uint8_t)(h % ULINK_DYN_POOL_SIZE));
}

void ulink_identity_encode(const ulink_identity_t *id, uint8_t out[ULINK_IDENTIFY_LEN])
{
	out[0] = id->proto;
	out[1] = id->flags;
	ulink_put16(out + 2, id->vendor);
	ulink_put16(out + 4, id->module_type);
	out[6] = id->hw_rev;
	out[7] = id->fw_major;
	out[8] = id->fw_minor;
	out[9] = id->fw_patch;
	memcpy(out + 10, id->uid, ULINK_UID_LEN);
	out[22] = id->groups;
	out[23] = id->caps;
}

void ulink_identity_decode(ulink_identity_t *id, const uint8_t in[ULINK_IDENTIFY_LEN])
{
	id->proto = in[0];
	id->flags = in[1];
	id->vendor = ulink_get16(in + 2);
	id->module_type = ulink_get16(in + 4);
	id->hw_rev = in[6];
	id->fw_major = in[7];
	id->fw_minor = in[8];
	id->fw_patch = in[9];
	memcpy(id->uid, in + 10, ULINK_UID_LEN);
	id->groups = in[22];
	id->caps = in[23];
}

void ulink_desc_encode(const ulink_desc_t *d, uint8_t out[ULINK_DESC_LEN])
{
	out[0] = d->first_id;
	out[1] = d->count;
	out[2] = d->type;
	out[3] = d->flags;
	ulink_put16(out + 4, d->min);
	ulink_put16(out + 6, d->max);
	memcpy(out + 8, d->name, 8);
}

void ulink_desc_decode(ulink_desc_t *d, const uint8_t in[ULINK_DESC_LEN])
{
	d->first_id = in[0];
	d->count = in[1];
	d->type = in[2];
	d->flags = in[3];
	d->min = ulink_get16(in + 4);
	d->max = ulink_get16(in + 6);
	memcpy(d->name, in + 8, 8);
}

void ulink_header_encode(const ulink_image_header_t *h, uint8_t out[ULINK_HEADER_LEN])
{
	memset(out, 0, ULINK_HEADER_LEN);
	ulink_put32(out + 0, h->magic);
	ulink_put16(out + 4, h->vendor);
	ulink_put16(out + 6, h->module_type);
	out[8] = h->hw_rev;
	out[9] = h->fw_major;
	out[10] = h->fw_minor;
	out[11] = h->fw_patch;
	ulink_put32(out + 12, h->size);
	ulink_put32(out + 16, h->crc32);
	ulink_put32(out + 28, ulink_crc32(out, 28));
}

bool ulink_header_decode(ulink_image_header_t *h, const uint8_t in[ULINK_HEADER_LEN])
{
	h->magic = ulink_get32(in + 0);
	h->vendor = ulink_get16(in + 4);
	h->module_type = ulink_get16(in + 6);
	h->hw_rev = in[8];
	h->fw_major = in[9];
	h->fw_minor = in[10];
	h->fw_patch = in[11];
	h->size = ulink_get32(in + 12);
	h->crc32 = ulink_get32(in + 16);
	h->hdr_crc = ulink_get32(in + 28);
	return h->magic == ULINK_IMAGE_MAGIC && h->hdr_crc == ulink_crc32(in, 28);
}

void ulink_boot_info_encode(const ulink_boot_info_t *i, uint8_t out[ULINK_BOOT_INFO_LEN])
{
	out[0] = i->boot_ver;
	ulink_put16(out + 1, i->page);
	ulink_put32(out + 3, i->app_base);
	ulink_put32(out + 7, i->image_max);
	out[11] = i->t_page_ms;
}

void ulink_boot_info_decode(ulink_boot_info_t *i, const uint8_t in[ULINK_BOOT_INFO_LEN])
{
	i->boot_ver = in[0];
	i->page = ulink_get16(in + 1);
	i->app_base = ulink_get32(in + 3);
	i->image_max = ulink_get32(in + 7);
	i->t_page_ms = in[11];
}

const ulink_desc_t *ulink_desc_find(const ulink_desc_t *groups, uint8_t ngroups, unsigned id)
{
	for (uint8_t g = 0; g < ngroups; g++)
		if (id >= groups[g].first_id && id < (unsigned)groups[g].first_id + groups[g].count)
			return &groups[g];
	return NULL;
}

bool ulink_desc_in_range(const ulink_desc_t *d, uint16_t v)
{
	if (d->type == ULINK_T_S16)
		return (int16_t)v >= (int16_t)d->min && (int16_t)v <= (int16_t)d->max;
	if (d->type == ULINK_T_BITS16 || d->type == ULINK_T_TRIGGER)
		return true;
	return v >= d->min && v <= d->max;
}
