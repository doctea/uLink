/*
 * uLink — bootloader core: SYS + ADDR + BOOT services over a flash HAL.
 * Portable (runs in the simulator); boot/py32 wraps it with the LL I2C driver.
 *
 * Flash layout (addresses absolute):
 *   app_base                 image header (32 B used), area = max(ULINK_HDR_AREA, page)
 *   app_base + hdr_area      image (vector table first), up to image_max bytes
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_BOOT_H
#define ULINK_BOOT_H

#include "ulink_target.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef ULINK_BOOT_MAX_PAGE
#define ULINK_BOOT_MAX_PAGE 128
#endif

#define ULINK_BOOT_VERSION 1

typedef struct {
	/* all return 0 on success. program() always gets exactly one page, page aligned */
	int (*erase_page)(void *ctx, uint32_t addr);
	int (*program)(void *ctx, uint32_t addr, const uint8_t *data, uint32_t len);
	void (*read)(void *ctx, uint32_t addr, uint8_t *buf, uint32_t len);
} ulink_flash_hal_t;

typedef struct {
	uint32_t app_base;  /* page aligned */
	uint32_t image_max; /* bytes */
	uint16_t page;      /* flash page size, multiple of ULINK_BOOT_CHUNK, <= ULINK_BOOT_MAX_PAGE */
	uint8_t t_page_ms;  /* worst case erase + program of one page */
} ulink_boot_cfg_t;

enum { ULINK_BOOT_OP_NONE = 0, ULINK_BOOT_OP_BEGIN, ULINK_BOOT_OP_PROGRAM, ULINK_BOOT_OP_COMMIT };

typedef struct {
	ulink_target_t t;
	const ulink_flash_hal_t *flash;
	ulink_boot_cfg_t cfg;
	uint32_t hdr_area;

	bool begun;
	uint32_t next_off;  /* next expected image offset */
	uint32_t page_off;  /* image offset of pagebuf */
	uint32_t last_off;  /* last accepted chunk: a retransmission of it is a no-op */
	uint8_t last_len;
	volatile uint8_t op;
	uint8_t op_cmd;     /* command that started op: its outcome lands in last_cmd/last_result */
	uint8_t pagebuf[ULINK_BOOT_MAX_PAGE];
	uint8_t hdr[ULINK_HEADER_LEN];
} ulink_boot_t;

/* identity: vendor/module_type/hw_rev/uid of this board. fw_* are taken from the installed image */
bool ulink_boot_init(ulink_boot_t *b, const ulink_target_hal_t *hal, void *ctx, const ulink_identity_t *id,
                     uint8_t persisted_addr, const ulink_flash_hal_t *flash, const ulink_boot_cfg_t *cfg);

/* header present, intact and made for this board (does not check the image CRC) */
bool ulink_boot_app_valid(ulink_boot_t *b);
uint32_t ulink_boot_image_base(const ulink_boot_t *b);

void ulink_boot_on_receive(ulink_boot_t *b, bool general_call, const uint8_t *buf, uint8_t len);
uint8_t ulink_boot_response(ulink_boot_t *b, const uint8_t **buf);
/* main loop: runs flash operations, then deferred address/reset */
void ulink_boot_poll(ulink_boot_t *b);

#ifdef __cplusplus
}
#endif

#endif /* ULINK_BOOT_H */
