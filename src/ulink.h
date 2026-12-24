/*
 * uLink — brain <-> expander protocol for uMODULAR (see PROTOCOL.md)
 * Shared definitions: frame layout, command ids, codecs, CRCs.
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_H
#define ULINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ULINK_PROTO_VERSION 2

/* frames: request [cmd][len][payload][pec], response [result][cmd][len][payload][pec] */
#define ULINK_MAX_PAYLOAD   68
#define ULINK_REQ_OVERHEAD  3
#define ULINK_RESP_OVERHEAD 4
#define ULINK_MAX_REQ       (ULINK_MAX_PAYLOAD + ULINK_REQ_OVERHEAD)
#define ULINK_MAX_RESP      (ULINK_MAX_PAYLOAD + ULINK_RESP_OVERHEAD)

#define ULINK_UID_LEN 12

/* addresses */
#define ULINK_ADDR_GC             0x00
#define ULINK_ADDR_ASSIGNED_FIRST 0x10
#define ULINK_ADDR_ASSIGNED_LAST  0x3B
#define ULINK_DYN_POOL_SIZE       32

/* commands: service << 4 | command */
enum {
	ULINK_SYS_STATUS      = 0x00,
	ULINK_SYS_IDENTIFY    = 0x01,
	ULINK_SYS_RESET       = 0x02,
	ULINK_SYS_ENTER_BOOT  = 0x03,
	ULINK_SYS_LINE        = 0x04,

	ULINK_ADDR_RELEASE    = 0x10,
	ULINK_ADDR_REROLL     = 0x11,
	ULINK_ADDR_ASSIGN     = 0x12,
	ULINK_ADDR_EVICT      = 0x14, /* general call only, even code only */

	ULINK_PARAM_DESC      = 0x20,
	ULINK_PARAM_GET       = 0x21,
	ULINK_PARAM_SET       = 0x22,
	ULINK_PARAM_NOTIFY    = 0x23,
	ULINK_PARAM_SET_MASK  = 0x24,
	ULINK_PARAM_STAGE     = 0x25,

	ULINK_EVENT_READ      = 0x30,

	ULINK_BOOT_INFO       = 0x40,
	ULINK_BOOT_BEGIN      = 0x41,
	ULINK_BOOT_WRITE      = 0x42,
	/* 0x43 reserved */
	ULINK_BOOT_COMMIT     = 0x44,
	ULINK_BOOT_RUN        = 0x45,

	ULINK_CLOCK_SET       = 0x50
};

#define ULINK_SVC(cmd) ((uint8_t)((cmd) >> 4))
enum { ULINK_SVC_SYS = 0, ULINK_SVC_ADDR, ULINK_SVC_PARAM, ULINK_SVC_EVENT, ULINK_SVC_BOOT, ULINK_SVC_CLOCK };

/* result codes (response byte 0, STATUS.last_result) */
enum {
	ULINK_OK = 0,
	ULINK_BUSY,
	ULINK_BAD_CMD,
	ULINK_BAD_LEN,
	ULINK_BAD_ARG,
	ULINK_BAD_PEC,
	ULINK_DENIED,
	ULINK_BAD_IMAGE,
	ULINK_FLASH_ERR
};

/* host side bus errors (negative, never on the wire) */
#define ULINK_E_BUS   (-1) /* NACK / timeout */
#define ULINK_E_PEC   (-2) /* response PEC mismatch: corruption or address collision */
#define ULINK_E_PROTO (-3) /* malformed response, wrong echo */
#define ULINK_E_ARG   (-4) /* bad call argument */
#define ULINK_E_STATE (-5) /* node in the wrong state / identity mismatch */
#define ULINK_E_TIMEOUT (-6)

/* STATUS / IDENTIFY flags */
#define ULINK_F_EVT_PENDING 0x01
#define ULINK_F_BOOTLOADER  0x02
#define ULINK_F_ASSIGNED    0x04
#define ULINK_F_APP_VALID   0x08
#define ULINK_F_BUSY        0x10
#define ULINK_F_OUTPUTS_OFF 0x20 /* the module's outputs are disabled, e.g. its rack supply is missing */
#define ULINK_F_LINE        0x40 /* the brain gave pin 3 a role, also OFF, since the node started */

/* IDENTIFY caps */
#define ULINK_CAP_IRQ   0x01 /* has parameters that notify */
#define ULINK_CAP_SYNC  0x02 /* can take pin 3 as SYNC */
#define ULINK_CAP_BOOT  0x04

/* what bus pin 3 is on this port. A node never drives it until the host says IRQ */
enum { ULINK_LINE_OFF = 0, ULINK_LINE_IRQ, ULINK_LINE_SYNC };

/* parameter types */
enum { ULINK_T_U16 = 0, ULINK_T_S16, ULINK_T_BOOL, ULINK_T_BITS16, ULINK_T_ENUM, ULINK_T_TRIGGER };

/* parameter flags */
#define ULINK_P_R         0x01
#define ULINK_P_W         0x02
#define ULINK_P_NOTIFY    0x04
#define ULINK_P_SYNC      0x08 /* can be staged for the next SYNC edge */
#define ULINK_P_NOTIFY_ON 0x10

#define ULINK_KEY_RESET 0x5AFE
#define ULINK_KEY_BOOT  0xB007

#define ULINK_TICK_US 100

/* Critical section around state shared between the I2C ISR and the main loop.
 * Ports define these (e.g. __disable_irq()/__enable_irq() on Cortex-M). */
#ifndef ULINK_CRITICAL_BEGIN
#define ULINK_CRITICAL_BEGIN()
#define ULINK_CRITICAL_END()
#endif

/* payload sizes */
#define ULINK_STATUS_LEN    6
#define ULINK_IDENTIFY_LEN  24
#define ULINK_DESC_LEN      16
#define ULINK_EVENT_LEN     5
#define ULINK_EVENT_HDR_LEN 4
#define ULINK_BOOT_INFO_LEN 12
#define ULINK_HEADER_LEN    32

#define ULINK_GET_MAX        32
#define ULINK_SET_MAX        32
#define ULINK_MASK_MAX       16 /* values in one SET_MASK / STAGE */
#define ULINK_EVICT_MAX      16 /* addresses in one EVICT */
#define ULINK_CLOCK_LEN      7
#define ULINK_EVENT_READ_MAX 12
#define ULINK_BOOT_CHUNK     64

/* firmware image */
#define ULINK_IMAGE_MAGIC   0x31464C55UL /* "ULF1" */
#define ULINK_HDR_AREA      0x100        /* header area before the image (vector table alignment) */
#define ULINK_HW_REV_ANY    0xFF

typedef struct {
	uint8_t proto;
	uint8_t flags;
	uint16_t vendor;
	uint16_t module_type;
	uint8_t hw_rev;
	uint8_t fw_major, fw_minor, fw_patch;
	uint8_t uid[ULINK_UID_LEN];
	uint8_t groups;
	uint8_t caps;
} ulink_identity_t;

typedef struct {
	uint8_t first_id;
	uint8_t count;
	uint8_t type;
	uint8_t flags;
	uint16_t min;
	uint16_t max;
	char name[8];
} ulink_desc_t;

/* What a module type offers, shared by the brain and the module's firmware: one header per type
 * in modules/. Ids keep their meaning forever: a new firmware may add parameters, never change them */
typedef struct {
	uint16_t vendor;
	uint16_t module_type;
	const ulink_desc_t *params; /* groups of consecutive ids */
	uint8_t nparams;
	/* optional, mask_count 0 = none: one BITS16 parameter and the BOOLs it mirrors */
	uint8_t mask_id, mask_first, mask_count;
} ulink_contract_t;

typedef struct {
	uint32_t magic;
	uint16_t vendor;
	uint16_t module_type;
	uint8_t hw_rev;
	uint8_t fw_major, fw_minor, fw_patch;
	uint32_t size;
	uint32_t crc32;
	uint32_t hdr_crc;
} ulink_image_header_t;

typedef struct {
	uint8_t boot_ver;
	uint16_t page;
	uint32_t app_base;
	uint32_t image_max;
	uint8_t t_page_ms;
} ulink_boot_info_t;

/* little endian helpers */
static inline void ulink_put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline uint16_t ulink_get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline void ulink_put32(uint8_t *p, uint32_t v) { ulink_put16(p, (uint16_t)v); ulink_put16(p + 2, (uint16_t)(v >> 16)); }
static inline uint32_t ulink_get32(const uint8_t *p) { return (uint32_t)ulink_get16(p) | ((uint32_t)ulink_get16(p + 2) << 16); }

/* CRC-8 SMBus PEC (poly 0x07, init 0). Chain calls by passing the previous result. */
uint8_t ulink_crc8(uint8_t crc, const uint8_t *data, size_t len);
/* CRC-32 IEEE. Raw state: start with ULINK_CRC32_INIT, finish with ^ ULINK_CRC32_INIT. */
#define ULINK_CRC32_INIT 0xFFFFFFFFUL
uint32_t ulink_crc32_update(uint32_t state, const uint8_t *data, size_t len);
uint32_t ulink_crc32(const uint8_t *data, size_t len);

/* addressing */
uint8_t ulink_dyn_addr_at(uint8_t index);           /* index 0..31 -> pool address */
bool ulink_is_dyn_addr(uint8_t addr);
bool ulink_is_assigned_addr(uint8_t addr);
uint8_t ulink_dyn_addr(const uint8_t uid[ULINK_UID_LEN], uint8_t seed);

/* parameter tables */
const ulink_desc_t *ulink_desc_find(const ulink_desc_t *groups, uint8_t ngroups, unsigned id); /* NULL: no such id */
bool ulink_desc_in_range(const ulink_desc_t *d, uint16_t value);

/* codecs */
void ulink_identity_encode(const ulink_identity_t *id, uint8_t out[ULINK_IDENTIFY_LEN]);
void ulink_identity_decode(ulink_identity_t *id, const uint8_t in[ULINK_IDENTIFY_LEN]);
void ulink_desc_encode(const ulink_desc_t *d, uint8_t out[ULINK_DESC_LEN]);
void ulink_desc_decode(ulink_desc_t *d, const uint8_t in[ULINK_DESC_LEN]);
void ulink_header_encode(const ulink_image_header_t *h, uint8_t out[ULINK_HEADER_LEN]); /* fills hdr_crc */
bool ulink_header_decode(ulink_image_header_t *h, const uint8_t in[ULINK_HEADER_LEN]);  /* false: bad magic/crc */
void ulink_boot_info_encode(const ulink_boot_info_t *i, uint8_t out[ULINK_BOOT_INFO_LEN]);
void ulink_boot_info_decode(ulink_boot_info_t *i, const uint8_t in[ULINK_BOOT_INFO_LEN]);

#ifdef __cplusplus
}
#endif

#endif /* ULINK_H */
