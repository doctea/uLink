/* host-only (tests / simulator): empty in Arduino and PlatformIO builds, where a
 * firmware tree that includes this repo as a submodule compiles every source file */
#if !defined(ARDUINO)

/*
 * uLink — host-side tests on the simulated bus.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "../hal/posix_sim/ulink_sim.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_EQ(a, b) do { long _a = (long)(a), _b = (long)(b); checks++; if (_a != _b) { failures++; \
	printf("  FAIL %s:%d: %s == %s (%ld != %ld)\n", __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)

/* a track_strip-like module */
enum { P_BTN = 0, P_LED = 32, P_CV = 56, P_WO = 60 };
static const ulink_desc_t strip_groups[] = {
	{ P_BTN, 24, ULINK_T_BOOL, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1, "button" },
	{ P_LED, 24, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 255, "led" },
	{ P_CV, 4, ULINK_T_S16, ULINK_P_R | ULINK_P_W | ULINK_P_LATCHED, (uint16_t)-5000, 5000, "cv" },
	{ P_WO, 1, ULINK_T_U16, ULINK_P_W, 0, 1000, "wo" },
};
#define NGROUPS (uint8_t)(sizeof(strip_groups) / sizeof(strip_groups[0]))

static uint8_t factory[2048];

static ulink_identity_t ident_for(uint32_t n)
{
	ulink_identity_t id;
	memset(&id, 0, sizeof(id));
	id.vendor = 0x0001;
	id.module_type = 0x0010;
	id.hw_rev = 1;
	for (int i = 0; i < ULINK_UID_LEN; i++)
		id.uid[i] = (uint8_t)((n * 2654435761u) >> (i % 4 * 8)) ^ (uint8_t)(i * 31);
	id.uid[0] = (uint8_t)n;
	id.uid[1] = (uint8_t)(n >> 8);
	return id;
}

static ulink_sim_bus_t bus;
static ulink_sim_dev_t devs[24];
static ulink_host_node_t nodes[24];
static ulink_host_t host;

static void setup(int ndev, const uint32_t *uids)
{
	ulink_sim_bus_init(&bus);
	for (int i = 0; i < ndev; i++) {
		ulink_identity_t id = ident_for(uids ? uids[i] : (uint32_t)(i + 1));
		ulink_sim_dev_init(&devs[i], &id, strip_groups, NGROUPS);
		ulink_sim_dev_factory_image(&devs[i], factory, sizeof(factory), 1, 0, 0);
		ulink_sim_attach(&bus, &devs[i]);
	}
	ulink_host_init(&host, &ulink_sim_host_hal, &bus, nodes, 24);
}

static int node_of(int dev)
{
	for (int i = 0; i < 24; i++)
		if (nodes[i].present && memcmp(nodes[i].id.uid, devs[dev].ident.uid, ULINK_UID_LEN) == 0)
			return i;
	return -1;
}

static bool all_unique_and_matching(int ndev)
{
	for (int i = 0; i < ndev; i++) {
		int n = node_of(i);
		if (n < 0 || nodes[n].addr != ulink_sim_addr(&devs[i]) || !ulink_is_assigned_addr(nodes[n].addr))
			return false;
		for (int j = 0; j < i; j++)
			if (ulink_sim_addr(&devs[j]) == ulink_sim_addr(&devs[i]))
				return false;
	}
	return true;
}

static void test_crc(void)
{
	const uint8_t v[] = "123456789";
	CHECK_EQ(ulink_crc8(0, v, 9), 0xF4);
	CHECK_EQ(ulink_crc32(v, 9), 0xCBF43926UL);
	CHECK_EQ(ulink_dyn_addr_at(0), 0x40);
	CHECK_EQ(ulink_dyn_addr_at(16), 0x58);
	CHECK_EQ(ulink_dyn_addr_at(31), 0x67);
}

static void test_single(void)
{
	setup(1, NULL);
	CHECK(ulink_is_dyn_addr(ulink_sim_addr(&devs[0])));
	CHECK_EQ(ulink_host_enumerate(&host), 1);
	CHECK_EQ(nodes[0].addr, 0x10);
	CHECK_EQ(devs[0].persisted, 0x10);
	CHECK_EQ(nodes[0].id.module_type, 0x0010);
	CHECK_EQ(nodes[0].id.groups, NGROUPS);
	CHECK(nodes[0].id.caps & ULINK_CAP_IRQ);
	CHECK(nodes[0].id.flags & ULINK_F_ASSIGNED);
	CHECK_EQ(nodes[0].id.fw_major, 1);
}

/* craft UIDs that all land on the same dynamic address at seed 0 */
static void test_collisions(void)
{
	uint32_t uids[20];
	int k = 0;
	uint8_t target = 0;
	for (uint32_t n = 1; k < 8; n++) {
		ulink_identity_t id = ident_for(n);
		uint8_t a = ulink_dyn_addr(id.uid, 0);
		if (!target)
			target = a;
		if (a == target)
			uids[k++] = n;
	}
	for (uint32_t n = 100000; k < 20; n++)
		uids[k++] = n;
	setup(20, uids);
	int same = 0;
	for (int i = 0; i < 20; i++)
		same += ulink_sim_addr(&devs[i]) == target;
	CHECK(same >= 8);
	CHECK_EQ(ulink_host_enumerate(&host), 20);
	CHECK(all_unique_and_matching(20));

	/* power cycle everything: persisted addresses, same slots, no re-roll */
	int slot[20];
	for (int i = 0; i < 20; i++)
		slot[i] = node_of(i);
	for (int i = 0; i < 20; i++)
		ulink_sim_power_cycle(&devs[i]);
	unsigned long before = bus.xfers;
	CHECK_EQ(ulink_host_enumerate(&host), 20);
	CHECK(all_unique_and_matching(20));
	for (int i = 0; i < 20; i++)
		CHECK_EQ(node_of(i), slot[i]);
	/* 44 assigned + 32 dynamic probes; NACKs are retried (retries + 1 attempts each) */
	CHECK(bus.xfers - before <= (44 + 32) * 3);
}

/* random UIDs, 16 nodes per bus (the ARCHITECTURE capacitance limit), many times */
static void test_enum_fuzz(void)
{
	uint32_t uids[16];
	uint64_t worst = 0, total = 0;
	int runs = 300, bad = 0;
	for (int run = 0; run < runs; run++) {
		for (int i = 0; i < 16; i++)
			uids[i] = (uint32_t)rand() * 2654435761u + (uint32_t)i;
		setup(16, uids);
		uint64_t t0 = bus.now_us;
		if (ulink_host_enumerate(&host) != 16 || !all_unique_and_matching(16))
			bad++;
		uint64_t dt = bus.now_us - t0;
		total += dt;
		if (dt > worst)
			worst = dt;
	}
	CHECK_EQ(bad, 0);
	printf("  16 new nodes: enumeration avg %.1f ms, worst %.1f ms (simulated 400 kHz)\n",
	       (double)total / runs / 1000.0, (double)worst / 1000.0);
}

static void test_assigned_collision(void)
{
	setup(3, NULL);
	devs[0].persisted = 0x12;
	devs[1].persisted = 0x12; /* two modules moved from different rigs */
	for (int i = 0; i < 3; i++)
		ulink_sim_power_cycle(&devs[i]);
	CHECK_EQ(ulink_sim_addr(&devs[0]), 0x12);
	CHECK_EQ(ulink_sim_addr(&devs[1]), 0x12);
	CHECK_EQ(ulink_host_enumerate(&host), 3);
	CHECK(all_unique_and_matching(3));
}

static int writes_seen;
static void on_write(void *user, uint8_t id, uint16_t v) { (void)user; (void)id; (void)v; writes_seen++; }
static uint8_t last_sync_cmd, last_sync_arg;
static void on_sync(void *user, uint8_t cmd, const uint8_t *p, uint8_t len)
{
	(void)user;
	last_sync_cmd = cmd;
	last_sync_arg = len ? p[0] : 0xEE;
}
static void app_setup(ulink_sim_dev_t *d) { ulink_node_set_callbacks(&d->node, on_write, on_sync, d); }

static void test_params(void)
{
	setup(2, NULL);
	devs[0].app_setup = app_setup;
	ulink_sim_power_cycle(&devs[0]);
	CHECK_EQ(ulink_host_enumerate(&host), 2);
	int n = node_of(0);

	ulink_desc_t d;
	CHECK_EQ(ulink_host_desc(&host, (uint8_t)n, 2, &d), 0);
	CHECK_EQ(d.first_id, P_CV);
	CHECK_EQ((int16_t)d.min, -5000);
	CHECK(strncmp(d.name, "cv", 8) == 0);
	CHECK_EQ(ulink_host_desc(&host, (uint8_t)n, NGROUPS, &d), ULINK_BAD_ARG);

	uint16_t leds[24], back[24];
	for (int i = 0; i < 24; i++)
		leds[i] = (uint16_t)(i * 10);
	writes_seen = 0;
	CHECK_EQ(ulink_host_set(&host, (uint8_t)n, P_LED, leds, 24), 0); /* one 52 byte frame */
	CHECK_EQ(writes_seen, 24);
	CHECK_EQ(ulink_host_get(&host, (uint8_t)n, P_LED, back, 24), 0);
	CHECK(memcmp(leds, back, sizeof(leds)) == 0);
	uint8_t id;
	int dirty = 0;
	while (ulink_node_take_dirty(&devs[0].node, &id))
		dirty++;
	CHECK_EQ(dirty, 24);

	uint16_t v = 1;
	CHECK_EQ(ulink_host_set_checked(&host, (uint8_t)n, P_BTN, &v, 1), ULINK_DENIED);  /* read only */
	CHECK_EQ(ulink_host_get(&host, (uint8_t)n, P_WO, back, 1), ULINK_DENIED);         /* write only */
	v = 256;
	CHECK_EQ(ulink_host_set_checked(&host, (uint8_t)n, P_LED, &v, 1), ULINK_BAD_ARG); /* > max */
	uint16_t two[2] = { 5, 256 };
	CHECK_EQ(ulink_host_set_checked(&host, (uint8_t)n, P_LED + 22, two, 2), ULINK_BAD_ARG);
	CHECK_EQ(ulink_node_value(&devs[0].node, P_LED + 22), 220); /* applied whole or not at all */
	CHECK_EQ(ulink_host_get(&host, (uint8_t)n, 61, back, 1), ULINK_BAD_ARG);           /* no such id */

	/* latched CV on two modules: nothing moves until the broadcast */
	uint16_t cv = (uint16_t)-1234;
	int n1 = node_of(1);
	CHECK_EQ(ulink_host_set_checked(&host, (uint8_t)n, P_CV, &cv, 1), 0);
	CHECK_EQ(ulink_host_set_checked(&host, (uint8_t)n1, P_CV + 3, &cv, 1), 0);
	CHECK_EQ((int16_t)ulink_node_value(&devs[0].node, P_CV), -5000);
	CHECK_EQ(ulink_host_latch(&host, 0xFF), 0);
	CHECK_EQ((int16_t)ulink_node_value(&devs[0].node, P_CV), -1234);
	CHECK_EQ((int16_t)ulink_node_value(&devs[1].node, P_CV + 3), -1234);
	CHECK_EQ(last_sync_cmd, ULINK_SYNC_LATCH);
	cv = (uint16_t)-5001;
	CHECK_EQ(ulink_host_set_checked(&host, (uint8_t)n, P_CV, &cv, 1), ULINK_BAD_ARG);

	CHECK_EQ(ulink_host_transport(&host, 1), 0);
	CHECK_EQ(last_sync_cmd, ULINK_SYNC_TRANSPORT);
	CHECK_EQ(last_sync_arg, 1);

	/* a corrupted request is detected by the node and retried by the host */
	bus.corrupt_req = 1;
	v = 77;
	CHECK_EQ(ulink_host_set_checked(&host, (uint8_t)n, P_LED, &v, 1), 0);
	CHECK_EQ(ulink_node_value(&devs[0].node, P_LED), 77);
}

typedef struct { int count; uint8_t id[64]; uint16_t value[64]; uint32_t t[64]; } ev_log_t;
static void log_event(void *user, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us)
{
	ev_log_t *l = user;
	(void)node;
	if (l->count < 64) {
		l->id[l->count] = id;
		l->value[l->count] = value;
		l->t[l->count] = t_us;
	}
	l->count++;
}

/* an app that queries the bus from inside the event callback */
static ev_log_t reentrant_log;
static int reentrant_node;
static void query_in_callback(void *user, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us)
{
	uint16_t v[24];
	log_event(user, node, id, value, t_us);
	CHECK_EQ(ulink_host_get(&host, (uint8_t)reentrant_node, P_LED, v, 24), 0); /* reuses h->resp */
}

static void test_events(void)
{
	ev_log_t log;
	memset(&log, 0, sizeof(log));
	setup(2, NULL);
	CHECK_EQ(ulink_host_enumerate(&host), 2);
	ulink_host_on_event(&host, log_event, &log);
	ulink_node_t *nd = &devs[1].node;

	CHECK(!ulink_sim_host_hal.irq_asserted(&bus));
	CHECK_EQ(ulink_host_service(&host), 0);

	uint32_t t_press[6];
	for (int i = 0; i < 6; i++) {
		t_press[i] = (uint32_t)bus.now_us;
		ulink_node_post(nd, (uint8_t)(P_BTN + i), 1);
		ulink_sim_run(&bus, 700);
	}
	ulink_node_post(nd, P_BTN, 1); /* unchanged value: no event */
	CHECK(ulink_sim_host_hal.irq_asserted(&bus));
	ulink_sim_run(&bus, 3000); /* the brain is late; timestamps must not care */
	CHECK_EQ(ulink_host_service(&host), 6);
	CHECK(!ulink_sim_host_hal.irq_asserted(&bus));
	CHECK_EQ(log.count, 6);
	for (int i = 0; i < 6 && i < log.count; i++) {
		CHECK_EQ(log.id[i], P_BTN + i);
		long err = (long)log.t[i] - (long)t_press[i];
		CHECK(err > -ULINK_TICK_US * 2 && err < ULINK_TICK_US * 2);
	}

	/* lost response: the retry gets the same batch, nothing lost or doubled */
	log.count = 0;
	ulink_node_post(nd, P_BTN + 10, 1);
	ulink_node_post(nd, P_BTN + 11, 1);
	bus.corrupt_resp = 1;
	CHECK_EQ(ulink_host_read_events(&host, (uint8_t)node_of(1)), 2);
	CHECK_EQ(ulink_host_read_events(&host, (uint8_t)node_of(1)), 0);
	CHECK_EQ(log.count, 2);

	/* the callback may query the bus: the rest of the batch stays intact */
	memset(&reentrant_log, 0, sizeof(reentrant_log));
	reentrant_node = node_of(0);
	ulink_host_on_event(&host, query_in_callback, &reentrant_log);
	for (int i = 0; i < 4; i++)
		ulink_node_post(nd, (uint8_t)(P_BTN + 16 + i), (uint16_t)(100 + i));
	CHECK_EQ(ulink_host_read_events(&host, (uint8_t)node_of(1)), 4);
	CHECK_EQ(reentrant_log.count, 4);
	for (int i = 0; i < 4 && i < reentrant_log.count; i++) {
		CHECK_EQ(reentrant_log.id[i], P_BTN + 16 + i);
		CHECK_EQ(reentrant_log.value[i], 100 + i);
	}
	ulink_host_on_event(&host, log_event, &log);

	/* notify off: no events */
	CHECK_EQ(ulink_host_notify(&host, (uint8_t)node_of(1), P_BTN, 24, false), 0);
	ulink_node_post(nd, P_BTN + 3, 0);
	CHECK(!ulink_sim_host_hal.irq_asserted(&bus));
	CHECK_EQ(ulink_host_notify(&host, (uint8_t)node_of(1), P_BTN, 24, true), 0);

	/* overflow: newest dropped and counted */
	for (int i = 0; i < ULINK_NODE_QUEUE + 3; i++) {
		uint8_t pid = (uint8_t)(P_BTN + i);
		ulink_node_post(nd, pid, (uint16_t)(ulink_node_value(nd, pid) ^ 1));
	}
	uint8_t st[ULINK_STATUS_LEN];
	CHECK_EQ(ulink_host_status(&host, (uint8_t)node_of(1), st), 0);
	CHECK(st[4] > 0);
	CHECK(st[0] & ULINK_F_EVT_PENDING);
	log.count = 0;
	int got = 0;
	for (int i = 0; i < 10 && ulink_sim_host_hal.irq_asserted(&bus); i++)
		got += ulink_host_service(&host);
	CHECK_EQ(got, ULINK_NODE_QUEUE);
	CHECK(!ulink_sim_host_hal.irq_asserted(&bus));
}

/* ---- firmware update ---- */

typedef struct { const uint8_t *img; uint32_t size; int fail_after; ulink_sim_dev_t *pull; int reads; } src_t;
static int src_read(void *s, uint32_t off, uint8_t *buf, uint32_t len)
{
	src_t *src = s;
	if (src->fail_after >= 0 && src->reads++ == src->fail_after) {
		ulink_sim_power_cycle(src->pull); /* power pulled mid update */
		return -1;
	}
	memcpy(buf, src->img + off, len);
	return 0;
}

static uint8_t image[9000];

static void make_header(uint8_t out[ULINK_HEADER_LEN], uint16_t type, uint32_t size, uint32_t crc)
{
	ulink_image_header_t h = { ULINK_IMAGE_MAGIC, 0x0001, type, ULINK_HW_REV_ANY, 1, 2, 3, size, crc, 0 };
	ulink_header_encode(&h, out);
}

static bool flash_matches(ulink_sim_dev_t *d, const uint8_t *img, uint32_t size)
{
	return memcmp(d->flash + (ULINK_SIM_APP_BASE - ULINK_SIM_FLASH_BASE) + ULINK_HDR_AREA, img, size) == 0;
}

static void test_flash(bool stall)
{
	for (size_t i = 0; i < sizeof(image); i++)
		image[i] = (uint8_t)(rand() & 0xFF);
	uint32_t size = 8999; /* not a page multiple */
	uint8_t hdr[ULINK_HEADER_LEN];
	make_header(hdr, 0x0010, size, ulink_crc32(image, size));

	setup(3, NULL);
	bus.stall_nack = stall;
	CHECK_EQ(ulink_host_enumerate(&host), 3);
	int n = node_of(1);
	uint8_t addr_before = nodes[n].addr;
	src_t src = { image, size, -1, NULL, 0 };
	CHECK_EQ(ulink_host_flash(&host, (uint8_t)n, hdr, src_read, &src, NULL, NULL), 0);
	CHECK(!devs[1].in_boot);
	CHECK_EQ(devs[1].node.t.id.fw_minor, 2);
	CHECK_EQ(nodes[n].id.fw_patch, 3);
	CHECK_EQ(nodes[n].addr, addr_before); /* the bootloader kept the assigned address */
	CHECK(flash_matches(&devs[1], image, size));
	CHECK_EQ(devs[0].node.t.id.fw_minor, 0); /* neighbours untouched */
	CHECK_EQ(ulink_host_enumerate(&host), 3);
}

static void test_flash_power_loss(void)
{
	uint32_t size = 6000;
	uint8_t hdr[ULINK_HEADER_LEN];
	make_header(hdr, 0x0010, size, ulink_crc32(image, size));
	setup(2, NULL);
	CHECK_EQ(ulink_host_enumerate(&host), 2);
	int n = node_of(0);
	src_t src = { image, size, 40, &devs[0], 0 };
	CHECK(ulink_host_flash(&host, (uint8_t)n, hdr, src_read, &src, NULL, NULL) != 0);
	CHECK(devs[0].in_boot); /* header was erased by BEGIN: stays in the bootloader */

	/* after a reboot the host finds it in the bootloader and finishes the job */
	ulink_sim_power_cycle(&devs[0]);
	CHECK(devs[0].in_boot);
	CHECK_EQ(ulink_host_enumerate(&host), 2);
	n = node_of(0);
	CHECK(nodes[n].id.flags & ULINK_F_BOOTLOADER);
	CHECK(!(nodes[n].id.flags & ULINK_F_APP_VALID));
	src.fail_after = -1;
	CHECK_EQ(ulink_host_flash(&host, (uint8_t)n, hdr, src_read, &src, NULL, NULL), 0);
	CHECK(!devs[0].in_boot);
	CHECK(flash_matches(&devs[0], image, size));
}

static void test_flash_rejects(void)
{
	uint32_t size = 3000;
	uint8_t hdr[ULINK_HEADER_LEN];
	setup(1, NULL);
	CHECK_EQ(ulink_host_enumerate(&host), 1);
	src_t src = { image, size, -1, NULL, 0 };

	make_header(hdr, 0x0099, size, ulink_crc32(image, size)); /* another module type */
	CHECK_EQ(ulink_host_flash(&host, 0, hdr, src_read, &src, NULL, NULL), ULINK_E_STATE);
	CHECK(!devs[0].in_boot);

	make_header(hdr, 0x0010, size, ulink_crc32(image, size) ^ 1); /* image does not match */
	CHECK_EQ(ulink_host_flash(&host, 0, hdr, src_read, &src, NULL, NULL), ULINK_BAD_IMAGE);
	CHECK(devs[0].in_boot);
	ulink_sim_power_cycle(&devs[0]);
	CHECK(devs[0].in_boot);

	uint8_t bad[ULINK_HEADER_LEN];
	memcpy(bad, hdr, sizeof(bad));
	bad[12] ^= 1; /* header crc broken */
	CHECK_EQ(ulink_host_flash(&host, 0, bad, src_read, &src, NULL, NULL), ULINK_E_ARG);

	/* the app cannot be talked into BOOT commands */
	make_header(hdr, 0x0010, size, ulink_crc32(image, size));
	CHECK_EQ(ulink_host_flash(&host, 0, hdr, src_read, &src, NULL, NULL), 0);
	CHECK_EQ(ulink_host_query(&host, nodes[0].addr, ULINK_BOOT_INFO, NULL, 0, ULINK_BOOT_INFO_LEN), ULINK_BAD_CMD);
}

int main(void)
{
	for (size_t i = 0; i < sizeof(factory); i++)
		factory[i] = (uint8_t)i;
	srand(1);
	struct { const char *name; void (*fn)(void); } tests[] = {
		{ "crc", test_crc },
		{ "single", test_single },
		{ "collisions", test_collisions },
		{ "enum_fuzz", test_enum_fuzz },
		{ "assigned_collision", test_assigned_collision },
		{ "params", test_params },
		{ "events", test_events },
		{ "flash_power_loss", test_flash_power_loss },
		{ "flash_rejects", test_flash_rejects },
	};
	for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
		int before = failures;
		tests[i].fn();
		printf("%-20s %s\n", tests[i].name, failures == before ? "ok" : "FAILED");
	}
	int before = failures;
	test_flash(false);
	printf("%-20s %s\n", "flash", failures == before ? "ok" : "FAILED");
	before = failures;
	test_flash(true);
	printf("%-20s %s\n", "flash_stall_nack", failures == before ? "ok" : "FAILED");

	printf("\n%d checks, %d failures\n", checks, failures);
	return failures ? 1 : 0;
}

#endif /* !defined(ARDUINO) */
