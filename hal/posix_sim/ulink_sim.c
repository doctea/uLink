/* host-only (tests / simulator): empty in Arduino and PlatformIO builds, where a
 * firmware tree that includes this repo as a submodule compiles every source file */
#if !defined(ARDUINO)

/*
 * uLink — simulated I2C bus (see ulink_sim.h)
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "ulink_sim.h"
#include <string.h>

/* ---- target hal ---- */

static void t_set_address(void *ctx, uint8_t addr) { (void)ctx; (void)addr; }
static void t_irq(void *ctx, bool on)
{
	ulink_sim_dev_t *d = ctx;
	d->irq = on;
	if (on && (d->in_boot || d->node.t.line != ULINK_LINE_IRQ))
		d->line_abuse = true;
}
static void t_line(void *ctx, uint8_t mode) { (void)ctx; (void)mode; }
static uint32_t t_micros(void *ctx) { return (uint32_t)((ulink_sim_dev_t *)ctx)->bus->now_us; }
static void t_persist(void *ctx, uint8_t addr)
{
	ulink_sim_dev_t *d = ctx;
	if (d->persist_enabled)
		d->persisted = addr;
}
static void t_reset(void *ctx, bool boot) { ((ulink_sim_dev_t *)ctx)->reset_req = boot ? ULINK_RESET_BOOT : ULINK_RESET_APP; }

static const ulink_target_hal_t sim_target_hal = { t_set_address, t_irq, t_micros, t_persist, t_reset, t_line };

/* ---- flash hal ---- */

static uint8_t *flash_at(ulink_sim_dev_t *d, uint32_t addr, uint32_t len)
{
	if (addr < ULINK_SIM_FLASH_BASE || addr + len > ULINK_SIM_FLASH_BASE + ULINK_SIM_FLASH_SIZE)
		return NULL;
	return d->flash + (addr - ULINK_SIM_FLASH_BASE);
}

static int f_erase(void *ctx, uint32_t addr)
{
	ulink_sim_dev_t *d = ctx;
	uint8_t *p = flash_at(d, addr, ULINK_SIM_PAGE);
	if (!p || addr % ULINK_SIM_PAGE || d->bus->flash_fail || addr < ULINK_SIM_APP_BASE)
		return -1; /* the bootloader region is write protected */
	memset(p, 0xFF, ULINK_SIM_PAGE);
	return 0;
}

static int f_program(void *ctx, uint32_t addr, const uint8_t *data, uint32_t len)
{
	ulink_sim_dev_t *d = ctx;
	uint8_t *p = flash_at(d, addr, len);
	if (!p || addr % ULINK_SIM_PAGE || len != ULINK_SIM_PAGE || d->bus->flash_fail || addr < ULINK_SIM_APP_BASE)
		return -1;
	for (uint32_t i = 0; i < len; i++)
		p[i] &= data[i]; /* NOR: programming only clears bits */
	return 0;
}

static void f_read(void *ctx, uint32_t addr, uint8_t *buf, uint32_t len)
{
	uint8_t *p = flash_at(ctx, addr, len);
	if (p)
		memcpy(buf, p, len);
	else
		memset(buf, 0xFF, len);
}

static const ulink_flash_hal_t sim_flash_hal = { f_erase, f_program, f_read };

static const ulink_boot_cfg_t sim_boot_cfg = { ULINK_SIM_APP_BASE, ULINK_SIM_IMAGE_MAX, ULINK_SIM_PAGE, 3 };

/* ---- devices ---- */

void ulink_sim_bus_init(ulink_sim_bus_t *bus)
{
	memset(bus, 0, sizeof(*bus));
	bus->op_us = 3000;
}

void ulink_sim_dev_init(ulink_sim_dev_t *d, const ulink_identity_t *ident, const ulink_desc_t *groups, uint8_t ngroups)
{
	memset(d, 0, sizeof(*d));
	d->ident = *ident;
	d->groups = groups;
	d->ngroups = ngroups;
	d->persist_enabled = true;
	memset(d->flash, 0xFF, sizeof(d->flash));
}

void ulink_sim_dev_module(ulink_sim_dev_t *d, ulink_identity_t *ident, const ulink_contract_t *c)
{
	ident->vendor = c->vendor;
	ident->module_type = c->module_type;
	ulink_sim_dev_init(d, ident, c->params, c->nparams);
	d->mask_id = c->mask_id;
	d->mask_first = c->mask_first;
	d->mask_count = c->mask_count;
}

void ulink_sim_dev_factory_image(ulink_sim_dev_t *d, const uint8_t *image, uint32_t size,
                                 uint8_t fw_major, uint8_t fw_minor, uint8_t fw_patch)
{
	ulink_image_header_t h = { ULINK_IMAGE_MAGIC, d->ident.vendor, d->ident.module_type, d->ident.hw_rev,
	                           fw_major, fw_minor, fw_patch, size, ulink_crc32(image, size), 0 };
	uint32_t base = ULINK_SIM_APP_BASE - ULINK_SIM_FLASH_BASE;
	ulink_header_encode(&h, d->flash + base);
	memcpy(d->flash + base + ULINK_HDR_AREA, image, size);
}

static void dev_start(ulink_sim_dev_t *d)
{
	bool want_boot = d->reset_req == ULINK_RESET_BOOT;
	d->reset_req = ULINK_RESET_NONE;
	d->irq = false;
	d->busy_until = 0;
	d->boots++;
	/* what the real bootloader does at reset */
	ulink_boot_init(&d->boot, &sim_target_hal, d, &d->ident, d->persisted, &sim_flash_hal, &sim_boot_cfg);
	if (want_boot || !d->boot.t.app_valid) {
		d->in_boot = true;
		return;
	}
	d->in_boot = false;
	ulink_identity_t id = d->ident;
	id.fw_major = d->boot.t.id.fw_major; /* the app reports the version it was built with */
	id.fw_minor = d->boot.t.id.fw_minor;
	id.fw_patch = d->boot.t.id.fw_patch;
	ulink_contract_t c = { d->ident.vendor, d->ident.module_type, d->groups, d->ngroups, d->mask_id, d->mask_first, d->mask_count };
	d->contract = c;
	ulink_node_init(&d->node, &sim_target_hal, d, &id, &d->contract, d->persisted);
	if (d->app_setup)
		d->app_setup(d);
}

void ulink_sim_attach(ulink_sim_bus_t *bus, ulink_sim_dev_t *d)
{
	d->bus = bus;
	d->attached = true;
	bus->dev[bus->ndev++] = d;
	dev_start(d);
}

void ulink_sim_power_cycle(ulink_sim_dev_t *d)
{
	d->reset_req = ULINK_RESET_NONE;
	dev_start(d);
}

static ulink_target_t *target(ulink_sim_dev_t *d)
{
	return d->in_boot ? &d->boot.t : &d->node.t;
}

uint8_t ulink_sim_addr(const ulink_sim_dev_t *d)
{
	return d->in_boot ? d->boot.t.addr : d->node.t.addr;
}

static void main_loops(ulink_sim_bus_t *bus)
{
	for (int i = 0; i < bus->ndev; i++) {
		ulink_sim_dev_t *d = bus->dev[i];
		if (!d->attached)
			continue;
		if (d->in_boot) {
			if (d->boot.t.busy && bus->now_us < d->busy_until)
				continue; /* flash op still running */
			ulink_boot_poll(&d->boot);
		} else {
			ulink_node_poll(&d->node);
		}
		if (d->reset_req)
			dev_start(d);
	}
}

void ulink_sim_sync(ulink_sim_bus_t *bus)
{
	for (int i = 0; i < bus->ndev; i++)
		if (bus->dev[i]->attached && !bus->dev[i]->in_boot)
			ulink_node_sync(&bus->dev[i]->node);
}

void ulink_sim_run(ulink_sim_bus_t *bus, uint32_t us)
{
	bus->now_us += us;
	main_loops(bus);
}

int ulink_sim_xfer(void *ctx, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
	ulink_sim_bus_t *bus = ctx;
	ulink_sim_dev_t *match[ULINK_SIM_MAX_DEVS];
	int nm = 0;
	bool gc = addr == ULINK_ADDR_GC;

	bus->xfers++;
	bus->now_us += 10 + (uint64_t)(1 + wn + rn) * 9 * 25 / 10; /* ~400 kHz */

	for (int i = 0; i < bus->ndev; i++) {
		ulink_sim_dev_t *d = bus->dev[i];
		if (!d->attached)
			continue;
		if (gc || ulink_sim_addr(d) == addr) {
			if (bus->stall_nack && d->in_boot && d->boot.t.busy)
				continue;
			match[nm++] = d;
		}
	}
	if (nm == 0 || (gc && rn))
		return -1;

	if (wn) {
		uint8_t tmp[256];
		if (wn > sizeof(tmp))
			return -1;
		memcpy(tmp, w, wn);
		if (bus->corrupt_req > 0) {
			bus->corrupt_req--;
			tmp[wn - 1] ^= 0x10;
		}
		for (int i = 0; i < nm; i++) {
			ulink_sim_dev_t *d = match[i];
			if (d->in_boot) {
				ulink_boot_on_receive(&d->boot, gc, tmp, (uint8_t)wn);
				if (d->boot.t.busy && !d->busy_until)
					d->busy_until = bus->now_us + bus->op_us;
			} else {
				ulink_node_on_receive(&d->node, gc, tmp, (uint8_t)wn);
			}
		}
	}

	if (rn) {
		memset(r, 0xFF, rn);
		for (int i = 0; i < nm; i++) {
			ulink_target_t *t = target(match[i]);
			for (size_t k = 0; k < rn; k++)
				r[k] &= k < t->resp_len ? t->resp[k] : 0xFF; /* wired-AND */
		}
		if (bus->corrupt_resp > 0) {
			bus->corrupt_resp--;
			r[3] ^= 0x01;
		}
	}

	main_loops(bus);
	for (int i = 0; i < bus->ndev; i++)
		if (!bus->dev[i]->boot.t.busy)
			bus->dev[i]->busy_until = 0;
	return 0;
}

static uint32_t h_micros(void *ctx) { return (uint32_t)((ulink_sim_bus_t *)ctx)->now_us; }
static void h_delay(void *ctx, uint32_t ms) { ulink_sim_run(ctx, ms * 1000); }
static bool h_irq(void *ctx)
{
	ulink_sim_bus_t *bus = ctx;
	if (bus->irq_stuck)
		return true;
	for (int i = 0; i < bus->ndev; i++)
		if (bus->dev[i]->attached && bus->dev[i]->irq)
			return true;
	return false;
}

const ulink_host_hal_t ulink_sim_host_hal = { ulink_sim_xfer, h_micros, h_delay, h_irq };

#endif /* !defined(ARDUINO) */
