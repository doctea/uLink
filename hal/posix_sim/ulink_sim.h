/*
 * uLink — simulated I2C bus for host-side tests.
 *
 * Models what matters for the protocol: several targets at one address drive SDA
 * wired-AND, NOR flash (erase to 0xFF, program clears bits), reboot into the
 * bootloader / app, nodes that stall the bus while programming flash, and
 * fault injection on request/response bytes, and the SYNC wire (bus pin 3).
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_SIM_H
#define ULINK_SIM_H

#include "../../src/ulink_boot.h"
#include "../../src/ulink_host.h"
#include "../../src/ulink_node.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ULINK_SIM_MAX_DEVS   32
#define ULINK_SIM_FLASH_BASE 0x08000000UL
#define ULINK_SIM_FLASH_SIZE 0x10000UL /* PY32F003x8: 64 KB */
#define ULINK_SIM_PAGE       128
#define ULINK_SIM_APP_BASE   0x08001000UL
#define ULINK_SIM_IMAGE_MAX  (ULINK_SIM_FLASH_SIZE - 0x1000 - ULINK_HDR_AREA - ULINK_SIM_PAGE)

typedef struct ulink_sim_bus ulink_sim_bus_t;
typedef struct ulink_sim_dev ulink_sim_dev_t;

struct ulink_sim_dev {
	ulink_sim_bus_t *bus;
	bool attached;
	bool in_boot;
	ulink_node_t node;
	ulink_boot_t boot;
	ulink_identity_t ident;
	const ulink_desc_t *groups;
	uint8_t ngroups;
	uint8_t mask_id, mask_first, mask_count;
	ulink_contract_t contract;
	bool persist_enabled;
	uint8_t persisted;
	bool irq;
	bool line_abuse;   /* drove pin 3 without permission: must never happen */
	uint8_t reset_req; /* ULINK_RESET_* */
	int boots;
	uint64_t busy_until;
	void (*app_setup)(ulink_sim_dev_t *d); /* called each time the app starts */
	void *user;
	uint8_t flash[ULINK_SIM_FLASH_SIZE];
};

struct ulink_sim_bus {
	ulink_sim_dev_t *dev[ULINK_SIM_MAX_DEVS];
	int ndev;
	uint64_t now_us;
	unsigned long xfers;
	bool irq_stuck;    /* another bus holds a shared IRQ line low */
	int corrupt_req;   /* > 0: flip a bit in the next N request frames */
	int corrupt_resp;  /* > 0: flip a bit in the next N response reads */
	bool stall_nack;   /* a node programming flash NACKs (CPU stalled) */
	bool flash_fail;
	uint32_t op_us;    /* time a flash op takes (default 3 ms) */
};

extern const ulink_host_hal_t ulink_sim_host_hal;

void ulink_sim_bus_init(ulink_sim_bus_t *bus);
void ulink_sim_dev_init(ulink_sim_dev_t *d, const ulink_identity_t *ident, const ulink_desc_t *groups, uint8_t ngroups);
/* same, from a contract: fills ident->vendor and module_type */
void ulink_sim_dev_module(ulink_sim_dev_t *d, ulink_identity_t *ident, const ulink_contract_t *contract);
/* write a valid header + image directly into flash (factory programming over SWD) */
void ulink_sim_dev_factory_image(ulink_sim_dev_t *d, const uint8_t *image, uint32_t size,
                                 uint8_t fw_major, uint8_t fw_minor, uint8_t fw_patch);
void ulink_sim_attach(ulink_sim_bus_t *bus, ulink_sim_dev_t *d); /* plug in + power up */
void ulink_sim_power_cycle(ulink_sim_dev_t *d);
uint8_t ulink_sim_addr(const ulink_sim_dev_t *d);
void ulink_sim_sync(ulink_sim_bus_t *bus); /* one rising edge on pin 3 */
void ulink_sim_run(ulink_sim_bus_t *bus, uint32_t us); /* advance time, run main loops */

/* hal entry points (ctx = bus) */
int ulink_sim_xfer(void *ctx, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn);

#ifdef __cplusplus
}
#endif

#endif /* ULINK_SIM_H */
