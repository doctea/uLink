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
	{ P_CV, 4, ULINK_T_S16, ULINK_P_R | ULINK_P_W | ULINK_P_SYNC, (uint16_t)-5000, 5000, "cv" },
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
static uint32_t last_tick;
static void on_sync(void *user, uint32_t tick) { (void)user; last_tick = tick; }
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

/* ---- pin 3: SYNC, staging, clock ---- */

enum { G_GATE = 0, G_MASK = 16, G_PLAIN = 17 };
static const ulink_desc_t gate_groups[] = {
	{ G_GATE, 16, ULINK_T_BOOL, ULINK_P_R | ULINK_P_W, 0, 1, "gate" },
	{ G_MASK, 1, ULINK_T_BITS16, ULINK_P_R | ULINK_P_W | ULINK_P_SYNC, 0, 0xFFFF, "gates" },
	{ G_PLAIN, 1, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 9, "mode" },
};
static const ulink_desc_t cv_groups[] = {
	{ 0, 16, ULINK_T_S16, ULINK_P_R | ULINK_P_W | ULINK_P_SYNC, (uint16_t)-32768, 32767, "cv" },
};
static void gate_setup(ulink_sim_dev_t *d) { ulink_node_link_mask(&d->node, G_MASK, G_GATE, 16); }

/* devs[0] = cv16, devs[1] = gate16, devs[2] = track_strip */
static void setup_rack(uint8_t line)
{
	setup(3, NULL);
	devs[0].groups = cv_groups;
	devs[0].ngroups = 1;
	devs[1].groups = gate_groups;
	devs[1].ngroups = 3;
	devs[1].app_setup = gate_setup;
	for (int i = 0; i < 3; i++)
		ulink_sim_power_cycle(&devs[i]);
	host.line = line;
	CHECK_EQ(ulink_host_enumerate(&host), 3);
}

static void test_sync(void)
{
	setup_rack(ULINK_LINE_SYNC);
	uint8_t cv = (uint8_t)node_of(0), gate = (uint8_t)node_of(1), strip = (uint8_t)node_of(2);
	CHECK_EQ(nodes[cv].line, ULINK_LINE_SYNC);
	CHECK(nodes[cv].id.caps & ULINK_CAP_SYNC);
	CHECK(!(nodes[cv].id.caps & ULINK_CAP_IRQ)); /* output only */
	CHECK(nodes[cv].needs_clock);
	CHECK_EQ(ulink_host_clock(&host, true, 96, 1000), 0);
	CHECK(!nodes[cv].needs_clock);
	CHECK(devs[0].node.running);
	CHECK_EQ(devs[0].node.ppqn, 96);

	/* two modules, nothing moves before the edge, everything moves on it */
	uint16_t v[3] = { 100, 200, (uint16_t)-300 }, all = 0x8001;
	CHECK_EQ(ulink_host_stage(&host, cv, 0, 0x8011, v), 0); /* channels 0, 4, 15 */
	CHECK_EQ(ulink_host_stage(&host, gate, G_MASK, 1, &all), 0);
	CHECK_EQ(ulink_node_value(&devs[0].node, 0), 0);
	CHECK_EQ(ulink_node_value(&devs[1].node, G_MASK), 0);
	ulink_sim_sync(&bus);
	CHECK_EQ(ulink_node_value(&devs[0].node, 0), 100);
	CHECK_EQ(ulink_node_value(&devs[0].node, 4), 200);
	CHECK_EQ((int16_t)ulink_node_value(&devs[0].node, 15), -300);
	CHECK_EQ(ulink_node_value(&devs[0].node, 1), 0);
	CHECK_EQ(ulink_node_value(&devs[1].node, G_MASK), 0x8001);
	CHECK_EQ(ulink_node_value(&devs[1].node, G_GATE + 15), 1);
	CHECK_EQ(devs[0].node.next_tick, 1001);

	/* a live SET is applied at once and wins over an older staged value */
	CHECK_EQ(ulink_host_stage(&host, cv, 0, 1, &v[0]), 0);
	CHECK_EQ(ulink_host_set(&host, cv, 0, &v[1], 1), 0);
	CHECK_EQ(ulink_node_value(&devs[0].node, 0), 200);
	ulink_sim_sync(&bus);
	CHECK_EQ(ulink_node_value(&devs[0].node, 0), 200);

	/* refused as a whole: parameter that can't be staged, value out of range */
	uint16_t two[2] = { 1, 3 };
	uint8_t p[7] = { G_MASK, 3, 0 };
	ulink_put16(p + 3, two[0]);
	ulink_put16(p + 5, two[1]);
	CHECK_EQ(ulink_host_query(&host, nodes[gate].addr, ULINK_PARAM_STAGE, p, 7, ULINK_STATUS_LEN), ULINK_DENIED);
	CHECK_EQ(ulink_host_query(&host, nodes[gate].addr, ULINK_PARAM_STAGE, p, 6, ULINK_STATUS_LEN), ULINK_BAD_LEN);
	ulink_sim_sync(&bus);
	CHECK_EQ(ulink_node_value(&devs[1].node, G_MASK), 0x8001);

	/* a track_strip in the SYNC port never touches the line; its buttons are polled */
	ev_log_t log;
	memset(&log, 0, sizeof(log));
	ulink_host_on_event(&host, log_event, &log);
	ulink_node_post(&devs[2].node, P_BTN + 4, 1);
	CHECK(!devs[2].irq);
	ulink_sim_run(&bus, 2500);
	CHECK_EQ(ulink_host_service(&host), 1);
	CHECK_EQ(log.id[0], P_BTN + 4);
	CHECK_EQ(nodes[strip].line, ULINK_LINE_SYNC);
	for (int i = 0; i < 3; i++)
		CHECK(!devs[i].line_abuse);
}

/* a module that loads its hardware early: `loaded` is the shift register, `out` the outputs */
static uint16_t loaded, out;
static int live_writes;
static void gate_stage(void *user, uint8_t id, uint16_t v) { (void)user; if (id == G_MASK) loaded = v; }
static void gate_sync(void *user, uint32_t tick) { (void)user; (void)tick; out = loaded; }
static void gate_write(void *user, uint8_t id, uint16_t v)
{
	(void)user;
	live_writes++;
	if (id == G_MASK)
		loaded = out = v;
}
static void test_preload(void)
{
	setup_rack(ULINK_LINE_SYNC);
	uint8_t gate = (uint8_t)node_of(1);
	ulink_node_t *n = &devs[1].node;
	uint16_t v = 0x00F0, on = 1;
	loaded = out = 0;
	live_writes = 0;
	ulink_node_set_callbacks(n, gate_write, gate_sync, NULL);
	ulink_node_on_stage(n, gate_stage);
	CHECK_EQ(ulink_host_clock(&host, true, 96, 0), 0);
	CHECK_EQ(ulink_host_stage(&host, gate, G_MASK, 1, &v), 0);
	CHECK(loaded == 0x00F0 && out == 0);
	ulink_sim_sync(&bus);
	CHECK(out == 0x00F0 && ulink_node_value(n, G_MASK) == 0x00F0);
	CHECK_EQ(live_writes, 0); /* on_sync already did it */

	/* a gate played live between two edges sounds now and survives the next edge */
	v = 0x0F00;
	CHECK_EQ(ulink_host_stage(&host, gate, G_MASK, 1, &v), 0);
	CHECK_EQ(ulink_host_set(&host, gate, G_GATE, &on, 1), 0);
	CHECK(out == 0x00F1 && live_writes == 1);
	ulink_sim_sync(&bus);
	CHECK(out == 0x0F01 && ulink_node_value(n, G_MASK) == 0x0F01 && ulink_node_value(n, G_GATE) == 1);

	/* stop drops what was staged: it must not sound on the first tick after the next start */
	v = 0xFFFF;
	CHECK_EQ(ulink_host_stage(&host, gate, G_MASK, 1, &v), 0);
	CHECK_EQ(ulink_host_clock(&host, false, 96, 0), 0);
	CHECK_EQ(ulink_host_clock(&host, true, 96, 0), 0);
	ulink_sim_sync(&bus);
	CHECK(out == 0x0F01 && ulink_node_value(n, G_MASK) == 0x0F01);

	/* single gates are live only */
	uint8_t p[5] = { G_GATE, 1, 0, 1, 0 };
	CHECK_EQ(ulink_host_query(&host, nodes[gate].addr, ULINK_PARAM_STAGE, p, 5, ULINK_STATUS_LEN), ULINK_DENIED);
}

/* a staged trigger that a CLOCK_SET drops must not leave the previous one in the hardware */
static uint16_t trig_loaded;
static int trig_fired;
static void trig_stage(void *u, uint8_t id, uint16_t v) { (void)u; (void)id; trig_loaded = v; }
static void trig_sync(void *u, uint32_t tick)
{
	(void)u; (void)tick;
	if (trig_loaded)
		trig_fired++;
	trig_loaded = 0;
}
static void test_staged_trigger(void)
{
	static const ulink_desc_t g[] = {
		{ 0, 1, ULINK_T_TRIGGER, ULINK_P_W | ULINK_P_SYNC, 0, 0xFFFF, "fire" }
	};
	setup(0, NULL);
	ulink_identity_t id = ident_for(1);
	ulink_sim_dev_init(&devs[0], &id, g, 1);
	ulink_sim_dev_factory_image(&devs[0], factory, sizeof(factory), 1, 0, 0);
	ulink_sim_attach(&bus, &devs[0]);
	host.line = ULINK_LINE_SYNC;
	CHECK_EQ(ulink_host_enumerate(&host), 1);
	ulink_node_set_callbacks(&devs[0].node, NULL, trig_sync, NULL);
	ulink_node_on_stage(&devs[0].node, trig_stage);
	trig_fired = 0;
	trig_loaded = 0;
	uint16_t v = 1;
	CHECK_EQ(ulink_host_stage(&host, 0, 0, 1, &v), 0);
	ulink_sim_sync(&bus);
	CHECK_EQ(trig_fired, 1);
	v = 2;
	CHECK_EQ(ulink_host_stage(&host, 0, 0, 1, &v), 0);
	CHECK_EQ(ulink_host_clock_node(&host, 0, true, 96, 0), 0);
	ulink_sim_sync(&bus);
	CHECK_EQ(trig_fired, 1);
}

/* the wrong port: a CV module where pin 3 is IRQ still works, on arrival */
static void test_wrong_port(void)
{
	setup_rack(ULINK_LINE_IRQ);
	uint8_t cv = (uint8_t)node_of(0);
	uint16_t v = 1234;
	CHECK_EQ(nodes[cv].line, ULINK_LINE_OFF);
	CHECK_EQ(ulink_host_stage(&host, cv, 3, 1, &v), 0);
	CHECK_EQ(ulink_node_value(&devs[0].node, 3), 1234);
	ulink_sim_sync(&bus); /* IRQ edges of other modules are not ticks */
	CHECK_EQ(devs[0].node.next_tick, 0);
	uint8_t p[5] = { 0, 1, 0, 5, 0 };
	CHECK_EQ(ulink_host_query(&host, nodes[cv].addr, ULINK_PARAM_STAGE, p, 5, ULINK_STATUS_LEN), ULINK_DENIED);
}

/* the SYNC interrupt lands in the middle of a STAGE frame */
static int preempt_at;
static ulink_node_t *preempt_node;
static void preempt(void *user, uint8_t id, uint16_t v)
{
	(void)user; (void)v;
	if (id == preempt_at)
		ulink_node_sync(preempt_node);
}
static void test_stage_not_torn(void)
{
	setup_rack(ULINK_LINE_SYNC);
	uint8_t cv = (uint8_t)node_of(0);
	uint16_t v[16];
	for (int k = 0; k < 16; k++) {
		for (int i = 0; i < 16; i++)
			v[i] = (uint16_t)(1000 + k);
		ulink_host_stage(&host, cv, 0, 0xFFFF, v); /* left staged: the next frame replaces it */
		for (int i = 0; i < 16; i++)
			v[i] = (uint16_t)(2000 + k);
		uint16_t before = ulink_node_value(&devs[0].node, 0);
		preempt_at = k;
		preempt_node = &devs[0].node;
		ulink_node_on_stage(&devs[0].node, preempt);
		ulink_host_stage(&host, cv, 0, 0xFFFF, v);
		ulink_node_on_stage(&devs[0].node, NULL);
		for (int i = 0; i < 16; i++)
			CHECK_EQ(ulink_node_value(&devs[0].node, (uint8_t)i), before);
		ulink_sim_sync(&bus);
		for (int i = 0; i < 16; i++)
			CHECK_EQ(ulink_node_value(&devs[0].node, (uint8_t)i), 2000 + k);
	}
}

static void test_set_mask(void)
{
	setup_rack(ULINK_LINE_IRQ);
	uint8_t gate = (uint8_t)node_of(1), strip = (uint8_t)node_of(2);
	uint16_t v[3] = { 7, 8, 9 }, back[16], bad[2] = { 1, 256 };
	unsigned long x = bus.xfers;
	CHECK_EQ(ulink_host_set_mask(&host, strip, P_LED, 0x8101, v), 0);
	CHECK_EQ(bus.xfers - x, 1);
	CHECK_EQ(ulink_host_get(&host, strip, P_LED, back, 16), 0);
	CHECK(back[0] == 7 && back[1] == 0 && back[8] == 8 && back[15] == 9);
	CHECK_EQ(ulink_host_set_mask(&host, strip, P_LED, 0x0003, bad), 0);
	CHECK_EQ(ulink_node_value(&devs[2].node, P_LED), 7); /* whole or not at all */
	CHECK_EQ(ulink_host_set_mask(&host, strip, P_LED, 0, v), ULINK_E_ARG);

	/* gates and their mask are the same outputs, reported once under the mask id */
	uint16_t on = 1, m = 0x00F0;
	uint8_t id;
	CHECK_EQ(ulink_host_set(&host, gate, G_GATE + 3, &on, 1), 0);
	CHECK_EQ(ulink_node_value(&devs[1].node, G_MASK), 0x0008);
	CHECK(ulink_node_take_dirty(&devs[1].node, &id) && id == G_MASK && !ulink_node_take_dirty(&devs[1].node, &id));
	CHECK_EQ(ulink_host_set(&host, gate, G_MASK, &m, 1), 0);
	CHECK_EQ(ulink_host_get(&host, gate, G_GATE, back, 16), 0);
	for (int i = 0; i < 16; i++)
		CHECK_EQ(back[i], (m >> i) & 1);
}

/* a sequencer that works one tick ahead, with buttons and polling on the same bus */
static void test_song(void)
{
	setup_rack(ULINK_LINE_SYNC);
	uint8_t cv = (uint8_t)node_of(0), gate = (uint8_t)node_of(1);
	uint32_t period = 1250, bad = 0, late = 0, events = 0; /* 500 BPM at 96 ppqn */
	uint64_t edge = bus.now_us + period;
	ev_log_t log;
	memset(&log, 0, sizeof(log));
	ulink_host_on_event(&host, log_event, &log);
	CHECK_EQ(ulink_host_clock(&host, true, 96, 0), 0);
	uint16_t v[2] = { 0, 1 }, m = 0;
	ulink_host_stage(&host, cv, 2, 3, v);
	ulink_host_stage(&host, gate, G_MASK, 1, &m);
	for (uint32_t t = 0; t < 5000; t++) {
		if (bus.now_us < edge) /* a read may still be running at the edge: SYNC has its own wire */
			ulink_sim_run(&bus, (uint32_t)(edge - bus.now_us));
		edge += period;
		ulink_sim_sync(&bus); /* tick t */
		bad += ulink_node_value(&devs[0].node, 2) != (uint16_t)(t & 0x7FFF) || ulink_node_value(&devs[0].node, 3) != (uint16_t)((t + 1) & 0x7FFF);
		bad += ulink_node_value(&devs[1].node, G_MASK) != (uint16_t)t;
		bad += devs[0].node.next_tick != t + 1;
		if (rand() % 8 == 0) {
			uint8_t b = (uint8_t)(P_BTN + rand() % 24);
			ulink_node_post(&devs[2].node, b, ulink_node_value(&devs[2].node, b) ^ 1);
			events++;
		}
		v[0] = (uint16_t)((t + 1) & 0x7FFF);
		v[1] = (uint16_t)((t + 2) & 0x7FFF);
		m = (uint16_t)(t + 1);
		ulink_host_stage(&host, cv, 2, 3, v);
		ulink_host_stage(&host, gate, G_MASK, 1, &m);
		late += bus.now_us > edge; /* values for the next tick arrived after it */
		ulink_host_service_one(&host);
	}
	CHECK_EQ(bad, 0);
	CHECK_EQ(late, 0);
	ulink_sim_run(&bus, 5000);
	ulink_host_service(&host);
	CHECK_EQ(log.count, events);
}

static void test_polling(void)
{
	/* IRQ port: output-only modules are never read, and reading stops when the line is released */
	setup_rack(ULINK_LINE_IRQ);
	ev_log_t log;
	memset(&log, 0, sizeof(log));
	ulink_host_on_event(&host, log_event, &log);
	unsigned long x = bus.xfers;
	CHECK_EQ(ulink_host_service(&host), 0);
	CHECK_EQ(bus.xfers - x, 0);
	ulink_node_post(&devs[2].node, P_BTN, 1);
	CHECK_EQ(ulink_host_service(&host), 1);
	CHECK_EQ(bus.xfers - x, 1);

	/* a line shared with another bus stays low: one empty pass, then give up */
	bus.irq_stuck = true;
	x = bus.xfers;
	CHECK_EQ(ulink_host_service(&host), 0);
	CHECK_EQ(bus.xfers - x, 1);
	bus.irq_stuck = false;

	/* a read that failed for good is repeated although IRQ went high */
	ulink_node_post(&devs[2].node, P_BTN + 1, 1);
	bus.corrupt_resp = 3;
	CHECK_EQ(ulink_host_service_one(&host), ULINK_E_PEC);
	CHECK(!ulink_sim_host_hal.irq_asserted(&bus));
	CHECK_EQ(ulink_host_service_one(&host), 1);
	CHECK_EQ(log.count, 2);

	/* polled port: not more often than poll_us, and a backlog is emptied at once */
	setup_rack(ULINK_LINE_SYNC);
	ulink_host_on_event(&host, log_event, &log);
	ulink_sim_run(&bus, 3000);
	x = bus.xfers;
	for (int i = 0; i < 5; i++)
		CHECK_EQ(ulink_host_service_one(&host), 0);
	CHECK_EQ(bus.xfers - x, 1);
	for (int i = 0; i < 12; i++)
		ulink_node_post(&devs[2].node, (uint8_t)(P_BTN + i), 1);
	ulink_sim_run(&bus, 2000);
	CHECK_EQ(ulink_host_service(&host), 12);
}

/* a module of another protocol version is found, but only reflashing may touch it */
static void test_version(void)
{
	setup_rack(ULINK_LINE_IRQ);
	devs[2].node.t.id.proto = ULINK_PROTO_VERSION - 1;
	CHECK_EQ(ulink_host_enumerate(&host), 3);
	uint16_t v = 1;
	CHECK_EQ(ulink_host_set(&host, (uint8_t)node_of(2), P_LED, &v, 1), ULINK_E_ARG);
	CHECK_EQ(ulink_host_set(&host, (uint8_t)node_of(0), 0, &v, 1), 0);
}

/* a bus that loses every SYS_LINE */
static int no_line_xfer(void *ctx, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
	if (wn && w[0] == ULINK_SYS_LINE)
		return -1;
	return ulink_sim_xfer(ctx, addr, w, wn, r, rn);
}

/* a module that preloads its hardware: the main loop must not get the value again after the
 * edge, or it would write it over the next one that is already loaded */
static void on_stage_nop(void *u, uint8_t id, uint16_t v) { (void)u; (void)id; (void)v; }
static void test_dirty_live_only(void)
{
	setup_rack(ULINK_LINE_SYNC);
	uint8_t cv = (uint8_t)node_of(0), id;
	uint16_t v = 7;
	CHECK_EQ(ulink_host_stage(&host, cv, 3, 1, &v), 0);
	ulink_sim_sync(&bus);
	CHECK(ulink_node_take_dirty(&devs[0].node, &id) && id == 3); /* no on_stage: polled by the loop */
	ulink_node_on_stage(&devs[0].node, on_stage_nop);
	v = 8;
	CHECK_EQ(ulink_host_stage(&host, cv, 3, 1, &v), 0);
	ulink_sim_sync(&bus);
	CHECK_EQ(ulink_node_value(&devs[0].node, 3), 8);
	CHECK(!ulink_node_take_dirty(&devs[0].node, &id));
	CHECK_EQ(ulink_host_set(&host, cv, 4, &v, 1), 0);
	CHECK(ulink_node_take_dirty(&devs[0].node, &id) && id == 4);
}

static void test_check(void)
{
	setup_rack(ULINK_LINE_SYNC);
	uint8_t cv = (uint8_t)node_of(0);
	CHECK_EQ(ulink_host_clock(&host, true, 96, 0), 0);
	ulink_node_set_outputs_off(&devs[0].node, true);
	for (int i = 0; i < 3; i++)
		CHECK(ulink_host_check(&host) >= 0);
	CHECK(nodes[cv].flags & ULINK_F_OUTPUTS_OFF);
	CHECK(nodes[cv].flags & ULINK_F_LINE);
	CHECK(!nodes[cv].needs_clock);

	/* a module that rebooted gets pin 3 back and asks for the clock */
	ulink_sim_power_cycle(&devs[0]);
	CHECK_EQ(devs[0].node.t.line, ULINK_LINE_OFF);
	for (int i = 0; i < 3; i++)
		CHECK(ulink_host_check(&host) >= 0);
	CHECK_EQ(devs[0].node.t.line, ULINK_LINE_SYNC);
	CHECK(nodes[cv].needs_clock);
	CHECK(!(nodes[cv].flags & ULINK_F_OUTPUTS_OFF));

	/* the clock for that module only: what waits on the others stays */
	uint8_t gate = (uint8_t)node_of(1);
	uint16_t one = 1;
	CHECK_EQ(ulink_host_stage(&host, gate, G_MASK, 1, &one), 0);
	CHECK_EQ(ulink_host_clock_node(&host, cv, true, 96, 500), 0);
	CHECK(!nodes[cv].needs_clock);
	CHECK_EQ(devs[0].node.next_tick, 500);
	CHECK(devs[1].node.staged_mask[G_MASK / 8] >> (G_MASK % 8) & 1);
	CHECK_EQ(ulink_host_clock_node(&host, 99, true, 96, 0), ULINK_E_ARG);

	/* every try to enable pin 3 fails: the next check() has to try again */
	ulink_host_hal_t hal = ulink_sim_host_hal;
	hal.xfer = no_line_xfer;
	host.hal = &hal;
	ulink_sim_power_cycle(&devs[0]);
	for (int i = 0; i < 3; i++)
		ulink_host_check(&host);
	CHECK_EQ(devs[0].node.t.line, ULINK_LINE_OFF);
	CHECK_EQ(nodes[cv].line, ULINK_LINE_OFF);
	host.hal = &ulink_sim_host_hal;
	for (int i = 0; i < 3; i++)
		CHECK(ulink_host_check(&host) >= 0);
	CHECK_EQ(devs[0].node.t.line, ULINK_LINE_SYNC);
	CHECK_EQ(nodes[cv].line, ULINK_LINE_SYNC);
	CHECK(nodes[cv].needs_clock);
}

/* other chips on the bus: their addresses must never see a byte, and no module may get lost */
static const uint8_t other_chips[] = { 0x49, 0x4C, 0x4E, 0x10, 0x12 };
static unsigned long touched;
static int guarded_xfer(void *ctx, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
	touched += addr != 0 && memchr(other_chips, addr, sizeof(other_chips)) != NULL;
	return ulink_sim_xfer(ctx, addr, w, wn, r, rn);
}
static void test_skip(void)
{
	ulink_host_hal_t hal = ulink_sim_host_hal;
	uint32_t uids[16];
	uint8_t addr;
	int bad = 0, on_skipped = 0;
	hal.xfer = guarded_xfer;
	touched = 0;
	for (int run = 0; run < 200; run++) {
		for (int i = 0; i < 16; i++)
			uids[i] = (uint32_t)rand() * 2654435761u + (uint32_t)i;
		setup(16, uids);
		devs[3].persisted = 0x12; /* came from a rig without the other chips */
		ulink_sim_power_cycle(&devs[3]);
		if (run & 1) { /* a module without an app waits in its bootloader */
			memset(devs[5].flash, 0xFF, sizeof(devs[5].flash));
			ulink_sim_power_cycle(&devs[5]);
		}
		for (int i = 0; i < 16; i++)
			on_skipped += memchr(other_chips, ulink_sim_addr(&devs[i]), sizeof(other_chips)) != NULL;
		ulink_host_init(&host, &hal, &bus, nodes, 24);
		ulink_host_skip(&host, other_chips, sizeof(other_chips));
		bad += ulink_host_enumerate(&host) != 16 || !all_unique_and_matching(16);
		bad += ulink_host_find_uid(&host, devs[7].ident.uid, &addr) != 0;
	}
	CHECK_EQ(bad, 0);
	CHECK_EQ(touched, 0);
	CHECK(on_skipped > 200);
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
		{ "sync", test_sync },
		{ "preload", test_preload },
		{ "staged_trigger", test_staged_trigger },
		{ "wrong_port", test_wrong_port },
		{ "stage_not_torn", test_stage_not_torn },
		{ "set_mask", test_set_mask },
		{ "song", test_song },
		{ "polling", test_polling },
		{ "check", test_check },
		{ "dirty_live_only", test_dirty_live_only },
		{ "version", test_version },
		{ "skip", test_skip },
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
