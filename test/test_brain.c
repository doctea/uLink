/* host-only (tests / simulator): empty in Arduino and PlatformIO builds, where a
 * firmware tree that includes this repo as a submodule compiles every source file */
#if !defined(ARDUINO)

/*
 * uLink — the brain (ulink_brain.h) and the module contracts, on two simulated buses:
 * A is the SYNC port, B the IRQ port, C a port with nothing on pin 3.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "../hal/posix_sim/ulink_sim.h"
#include "../src/ulink_brain.h"
#include "../modules/track_strip.h"
#include "../modules/gate16.h"
#include "../modules/cv16.h"
#include "../modules/cv8gate8.h"
#include <stdio.h>
#include <string.h>

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_EQ(a, b) do { long _a = (long)(a), _b = (long)(b); checks++; if (_a != _b) { failures++; \
	printf("  FAIL %s:%d: %s == %s (%ld != %ld)\n", __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)

enum { A = 0, B, C, NBUS };
enum { CV = 0, GATES, STRIP, EXTRA }; /* link ids: plug order */

static ulink_sim_bus_t bus[NBUS];
static ulink_host_t host[NBUS];
static ulink_host_node_t nodes[NBUS][8];
static ulink_sim_dev_t cv, gates, strip, extra;
static ulink_brain_t b;
static ulink_link_t link[4];
static uint8_t image[2048];

/* transfers, and something that happens in the middle of one */
static struct { uint8_t addr, cmd, first, len; } xlog[256];
static int xlog_n;
static void (*before)(void), (*during)(void);

static void once(void (**hook)(void))
{
	void (*f)(void) = *hook;
	*hook = NULL;
	if (f)
		f();
}

static int xfer(void *ctx, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
	if (xlog_n < 256 && wn >= 3) {
		xlog[xlog_n].addr = addr;
		xlog[xlog_n].cmd = w[0];
		xlog[xlog_n].len = w[1];
		xlog[xlog_n++].first = w[2];
	}
	once(&before);
	int res = ulink_sim_xfer(ctx, addr, w, wn, r, rn);
	once(&during);
	return res;
}
static uint32_t h_micros(void *ctx) { return ulink_sim_host_hal.micros(ctx); }
static void h_delay(void *ctx, uint32_t ms) { ulink_sim_host_hal.delay_ms(ctx, ms); }
static bool h_irq(void *ctx) { return ulink_sim_host_hal.irq_asserted(ctx); }
static const ulink_host_hal_t hal_irq = { xfer, h_micros, h_delay, h_irq };
static const ulink_host_hal_t hal_plain = { xfer, h_micros, h_delay, NULL };

/* the critical section must be balanced, and no bus transfer may happen inside it */
static int depth, max_depth, wakes[NBUS];
static uint32_t enter(void *ctx) { (void)ctx; if (++depth > max_depth) max_depth = depth; return 0; }
static void leave(void *ctx, uint32_t s) { (void)ctx; (void)s; depth--; }
static void wake(void *ctx, uint8_t i) { (void)ctx; wakes[i]++; }
static const ulink_brain_port_t port = { enter, leave, wake };

static struct { uint8_t link, param; uint16_t value; } got[256];
static int got_n;
static void on_param(void *user, uint8_t l, uint8_t p, uint16_t v)
{
	(void)user;
	if (got_n < 256) {
		got[got_n].link = l;
		got[got_n].param = p;
		got[got_n++].value = v;
	}
}

static void module(ulink_sim_dev_t *d, ulink_sim_bus_t *on, const ulink_contract_t *c, uint8_t n)
{
	ulink_identity_t id;
	memset(&id, 0, sizeof(id));
	for (int i = 0; i < ULINK_UID_LEN; i++)
		id.uid[i] = (uint8_t)(n * 37 + i * 11);
	id.hw_rev = 1;
	ulink_sim_dev_module(d, &id, c);
	ulink_sim_dev_factory_image(d, image, sizeof(image), 1, 0, 0);
	ulink_sim_attach(on, d);
}

/* cv16 and gate16 on the SYNC port, track_strip on the IRQ port. All plugged, a cv8gate8 too that isn't there */
static void setup(void)
{
	static const uint8_t role[NBUS] = { ULINK_LINE_SYNC, ULINK_LINE_IRQ, ULINK_LINE_OFF };
	ulink_brain_init(&b, &port, NULL);
	for (int i = 0; i < NBUS; i++) {
		ulink_sim_bus_init(&bus[i]);
		ulink_host_init(&host[i], i == B ? &hal_irq : &hal_plain, &bus[i], nodes[i], 8);
		host[i].line = role[i];
		CHECK_EQ(ulink_brain_add_bus(&b, &host[i]), i);
	}
	module(&cv, &bus[A], &LINK_CV16, 1);
	module(&gates, &bus[A], &LINK_GATE16, 2);
	module(&strip, &bus[B], &LINK_TRACK_STRIP, 3);
	CHECK_EQ(ulink_brain_plug(&b, &link[CV], &LINK_CV16), CV);
	CHECK_EQ(ulink_brain_plug(&b, &link[GATES], &LINK_GATE16), GATES);
	CHECK_EQ(ulink_brain_plug(&b, &link[STRIP], &LINK_TRACK_STRIP), STRIP);
	CHECK_EQ(ulink_brain_plug(&b, &link[EXTRA], &LINK_CV8GATE8), EXTRA);
	ulink_brain_on_param(&b, on_param, NULL);
	got_n = xlog_n = 0;
	before = during = NULL;
}

static void service(void)
{
	for (uint8_t i = 0; i < NBUS; i++)
		ulink_brain_service(&b, i);
	while (ulink_brain_poll(&b)) {}
	CHECK_EQ(depth, 0);
}
/* time passes: enough background checks to see every module once */
static void pass(int checks_each)
{
	for (int k = 0; k < checks_each; k++) {
		for (int i = 0; i < NBUS; i++)
			ulink_sim_run(&bus[i], 100000);
		service();
	}
}
static uint16_t at(ulink_sim_dev_t *d, uint8_t id) { return ulink_node_value(&d->node, id); }

static void test_find(void)
{
	setup();
	/* set before anything was found: it gets there */
	CHECK(ulink_brain_set(&b, CV, CV16_RANGE + 2, 1));
	CHECK_EQ(ulink_brain_state(&b, CV), ULINK_LINK_MISSING);
	strip.node.value[STRIP_BUTTON + 7] = 1; /* held while the brain starts */
	CHECK_EQ(ulink_brain_scan(&b), 3);
	CHECK_EQ(ulink_brain_state(&b, CV), ULINK_LINK_READY);
	CHECK_EQ(ulink_brain_state(&b, GATES), ULINK_LINK_READY);
	CHECK_EQ(ulink_brain_state(&b, STRIP), ULINK_LINK_READY);
	CHECK_EQ(ulink_brain_state(&b, EXTRA), ULINK_LINK_MISSING); /* the other ids didn't move */
	CHECK_EQ(ulink_brain_state(&b, 9), ULINK_LINK_MISSING);
	service();
	CHECK_EQ(at(&cv, CV16_RANGE + 2), 1);
	CHECK_EQ(ulink_brain_get(&b, STRIP, STRIP_BUTTON + 7), 1); /* known, but no callback for it */
	CHECK_EQ(got_n, 0);

	/* refused at once */
	CHECK(!ulink_brain_set(&b, STRIP, STRIP_BUTTON, 1));   /* read only */
	CHECK(!ulink_brain_set(&b, STRIP, STRIP_LED, 256));    /* out of range */
	CHECK(!ulink_brain_set(&b, STRIP, STRIP_BUTTON + 24, 0)); /* no such parameter */
	CHECK(!ulink_brain_set(&b, 9, 0, 0));
	CHECK_EQ(ulink_brain_get(&b, 9, 0), 0);
	CHECK_EQ(ulink_brain_get(&b, CV, 200), 0);
	/* fine for a module that isn't there */
	CHECK(ulink_brain_set(&b, EXTRA, CV8GATE8_CV, (uint16_t)-100));
	CHECK_EQ((int16_t)ulink_brain_get(&b, EXTRA, CV8GATE8_CV), -100);

	/* it is plugged in later, on the port without a pin 3 line: found by the next scan */
	module(&extra, &bus[C], &LINK_CV8GATE8, 4);
	CHECK_EQ(ulink_brain_scan(&b), 4);
	service();
	CHECK_EQ(ulink_brain_state(&b, EXTRA), ULINK_LINK_READY);
	CHECK_EQ((int16_t)at(&extra, CV8GATE8_CV), -100);
	CHECK_EQ(ulink_brain_state(&b, STRIP), ULINK_LINK_READY);
	CHECK(!cv.line_abuse && !gates.line_abuse && !strip.line_abuse && !extra.line_abuse);
}

/* set and get never use the bus, whatever the number of values: one frame per 16 */
static void test_frames(void)
{
	setup();
	ulink_brain_scan(&b);
	service();
	unsigned long before = bus[A].xfers;
	int w = wakes[A];
	for (int k = 0; k < 50; k++)
		for (uint8_t i = 0; i < 16; i++)
			CHECK(ulink_brain_set(&b, CV, (uint8_t)(CV16_OUT + i), (uint16_t)(k * 10 + i)));
	CHECK_EQ(ulink_brain_get(&b, CV, CV16_OUT + 5), 495);
	CHECK_EQ(bus[A].xfers, before);
	CHECK(wakes[A] > w);
	xlog_n = 0;
	service();
	CHECK_EQ(xlog_n, 1);
	CHECK_EQ(xlog[0].len, 3 + 32);
	CHECK_EQ(at(&cv, CV16_OUT + 15), 505);
	/* the same value again is no traffic */
	ulink_brain_set(&b, CV, CV16_OUT, 490);
	xlog_n = 0;
	service();
	CHECK_EQ(xlog_n, 0);
}

static void test_clock(void)
{
	setup();
	ulink_brain_scan(&b);
	/* stopped: played live */
	ulink_brain_set(&b, CV, CV16_OUT, 11);
	service();
	CHECK_EQ(at(&cv, CV16_OUT), 11);

	/* start: tick 0 waits for its edge */
	ulink_brain_clock(&b, true, 96, 0);
	ulink_brain_set(&b, GATES, GATE16_ALL, 0x0101);
	ulink_brain_set(&b, GATES, GATE16_LED + 3, 0xF800);
	ulink_brain_set(&b, CV, CV16_OUT, 22);
	ulink_brain_set(&b, CV, CV16_SLEW, 5);
	service();
	CHECK(cv.node.running && gates.node.running);
	CHECK_EQ(cv.node.ppqn, 96);
	CHECK_EQ(cv.node.next_tick, 0);
	CHECK_EQ(at(&cv, CV16_OUT), 11);
	CHECK_EQ(at(&gates, GATE16_ALL), 0);
	CHECK_EQ(at(&gates, GATE16_LED + 3), 0xF800); /* a LED doesn't wait */
	ulink_sim_sync(&bus[A]);
	ulink_brain_tick(&b, 0);
	CHECK_EQ(at(&cv, CV16_OUT), 22);
	CHECK_EQ(at(&gates, GATE16_ALL), 0x0101);
	CHECK_EQ(cv.node.next_tick, 1);

	/* CV, then gates, then settings and LEDs, whatever the order of the calls */
	ulink_brain_set(&b, GATES, GATE16_LED, 1);
	ulink_brain_set(&b, CV, CV16_SLEW, 6);
	ulink_brain_set(&b, GATES, GATE16_ALL, 0x0102);
	ulink_brain_set(&b, CV, CV16_OUT + 1, 33);
	xlog_n = 0;
	ulink_brain_service(&b, A);
	CHECK_EQ(xlog[0].cmd, ULINK_PARAM_STAGE);
	CHECK_EQ(xlog[0].addr, ulink_sim_addr(&cv));
	CHECK_EQ(xlog[1].cmd, ULINK_PARAM_STAGE);
	CHECK_EQ(xlog[1].addr, ulink_sim_addr(&gates));
	CHECK_EQ(xlog[2].cmd, ULINK_PARAM_SET_MASK);
	CHECK_EQ(xlog[3].cmd, ULINK_PARAM_SET_MASK);

	/* one gate played live while the mask waits */
	ulink_brain_set(&b, GATES, GATE16_GATE + 15, 1);
	service();
	CHECK_EQ(at(&gates, GATE16_ALL), 0x8101);
	CHECK_EQ(ulink_brain_get(&b, GATES, GATE16_ALL), 0x8102);
	ulink_sim_sync(&bus[A]);
	ulink_brain_tick(&b, 1);
	CHECK_EQ(at(&gates, GATE16_ALL), 0x8102);
	CHECK_EQ(ulink_brain_get(&b, GATES, GATE16_GATE + 1), 1); /* the mask moved the single gates too */

	/* a mask replaces single gates that weren't sent yet: they must not sound a tick early */
	ulink_brain_set(&b, GATES, GATE16_GATE + 3, 1);
	ulink_brain_set(&b, GATES, GATE16_GATE + 3, 0);
	ulink_brain_set(&b, GATES, GATE16_ALL, 0x0008);
	service();
	CHECK_EQ(at(&gates, GATE16_ALL), 0x8102);
	ulink_sim_sync(&bus[A]);
	ulink_brain_tick(&b, 2);
	CHECK_EQ(at(&gates, GATE16_ALL), 0x0008);

	/* stop: what waited for an edge that never comes is played now, like everything after it */
	ulink_brain_set(&b, GATES, GATE16_ALL, 0);
	service();
	CHECK_EQ(at(&gates, GATE16_ALL), 0x0008);
	ulink_brain_clock(&b, false, 96, 0);
	service();
	CHECK(!gates.node.running);
	CHECK_EQ(at(&gates, GATE16_ALL), 0);
}

static void edge(void) { ulink_sim_sync(&bus[A]); ulink_brain_tick(&b, b.next_tick); }
static void test_edge_while_telling(void)
{
	setup();
	ulink_brain_scan(&b);
	service();
	/* before the module got the number, and after it */
	ulink_brain_clock(&b, true, 96, 500);
	before = edge;
	service();
	CHECK_EQ(cv.node.next_tick, 501);
	CHECK_EQ(gates.node.next_tick, 501);
	ulink_brain_clock(&b, true, 96, 700);
	during = edge;
	service();
	CHECK_EQ(cv.node.next_tick, 701);
	CHECK_EQ(gates.node.next_tick, 701);
}

static void test_events(void)
{
	setup();
	module(&extra, &bus[C], &LINK_TRACK_STRIP, 5); /* a second one, on a polled port */
	ulink_brain_scan(&b);
	service();
	CHECK_EQ(ulink_brain_state(&b, STRIP), ULINK_LINK_READY);
	uint32_t t = (uint32_t)bus[B].now_us;
	ulink_node_post(&strip.node, STRIP_BUTTON + 5, 1);
	ulink_sim_run(&bus[B], 3000);
	service();
	CHECK_EQ(got_n, 1);
	CHECK(got[0].link == STRIP && got[0].param == STRIP_BUTTON + 5 && got[0].value == 1);
	CHECK_EQ(ulink_brain_get(&b, STRIP, STRIP_BUTTON + 5), 1);
	CHECK(b.event_time - t < 200 || t - b.event_time < 200); /* when it was pressed, not when it was read */

	/* nobody plugged the second strip: ignored. Then the same calls, no IRQ */
	ulink_node_post(&extra.node, STRIP_BUTTON + 1, 1);
	ulink_sim_run(&bus[C], 3000);
	service();
	CHECK_EQ(got_n, 1);
}

static void test_two_alike_polled(void)
{
	setup();
	module(&extra, &bus[C], &LINK_TRACK_STRIP, 5);
	ulink_link_t second;
	CHECK_EQ(ulink_brain_plug(&b, &second, &LINK_TRACK_STRIP), 4);
	ulink_brain_scan(&b);
	service();
	CHECK_EQ(ulink_brain_state(&b, 4), ULINK_LINK_READY);
	ulink_node_post(&extra.node, STRIP_BUTTON + 1, 1);
	ulink_sim_run(&bus[C], 3000);
	service();
	CHECK_EQ(got_n, 1);
	CHECK(got[0].link == 4 && got[0].param == STRIP_BUTTON + 1);
	CHECK(ulink_brain_set(&b, 4, STRIP_LED + 1, 200));
	service();
	CHECK_EQ(at(&extra, STRIP_LED + 1), 200);
	CHECK_EQ(at(&strip, STRIP_LED + 1), 0);
}

static void test_damaged(void)
{
	setup();
	ulink_brain_scan(&b);
	ulink_brain_clock(&b, true, 96, 0);
	service();
	pass(4);
	ulink_brain_set(&b, GATES, GATE16_ALL, 0x00FF);
	ulink_brain_set(&b, GATES, GATE16_LED, 7);
	bus[A].corrupt_req = 2;
	ulink_brain_service(&b, A);
	CHECK_EQ(gates.node.t.damaged, 2);
	CHECK_EQ(at(&gates, GATE16_LED), 0); /* the bus said ACK, the module dropped it */
	pass(2);
	CHECK_EQ(at(&gates, GATE16_LED), 7);
	ulink_sim_sync(&bus[A]);
	CHECK_EQ(at(&gates, GATE16_ALL), 0x00FF);
	/* once, not for ever */
	unsigned long before = bus[A].xfers;
	pass(4);
	CHECK_EQ(bus[A].xfers - before, 4);
	/* a repeat that gets damaged too is repeated again */
	ulink_brain_set(&b, CV, CV16_SLEW, 9);
	bus[A].corrupt_req = 1;
	ulink_brain_service(&b, A);
	CHECK_EQ(at(&cv, CV16_SLEW), 0);
	pass(6);
	CHECK_EQ(at(&cv, CV16_SLEW), 9);
}

static void test_restart(void)
{
	setup();
	ulink_brain_scan(&b);
	ulink_brain_clock(&b, true, 96, 0);
	ulink_brain_set(&b, CV, CV16_OUT + 4, 1234);
	ulink_brain_set(&b, CV, CV16_RANGE + 4, 2);
	ulink_brain_set(&b, STRIP, STRIP_LED + 9, 99);
	ulink_node_post(&strip.node, STRIP_BUTTON + 9, 1);
	ulink_node_post(&strip.node, STRIP_BUTTON + 3, 1);
	service();
	CHECK_EQ(got_n, 2);
	ulink_sim_sync(&bus[A]);
	ulink_brain_tick(&b, 77);
	CHECK_EQ(at(&cv, CV16_OUT + 4), 1234);

	ulink_sim_power_cycle(&cv);
	ulink_sim_power_cycle(&strip);
	strip.node.value[STRIP_BUTTON + 3] = 1; /* still held, the other one was released meanwhile */
	pass(3);
	CHECK_EQ(ulink_brain_state(&b, CV), ULINK_LINK_READY);
	CHECK_EQ(at(&cv, CV16_RANGE + 4), 2);
	CHECK_EQ(cv.node.next_tick, 78);
	CHECK(cv.node.running);
	ulink_sim_sync(&bus[A]);
	CHECK_EQ(at(&cv, CV16_OUT + 4), 1234);
	CHECK_EQ(at(&strip, STRIP_LED + 9), 99);
	CHECK_EQ(got_n, 3);
	CHECK(got[2].param == STRIP_BUTTON + 9 && got[2].value == 0);
	/* and its buttons still work: seq numbers started again, so a lost answer isn't taken as read */
	ulink_node_post(&strip.node, STRIP_BUTTON + 1, 1);
	bus[B].corrupt_resp = 1;
	service();
	CHECK_EQ(got_n, 4);
	CHECK(!cv.line_abuse && !strip.line_abuse);
}

static void test_restart_polled(void)
{
	setup();
	module(&extra, &bus[C], &LINK_CV8GATE8, 4);
	ulink_brain_scan(&b);
	ulink_brain_set(&b, EXTRA, CV8GATE8_ALL, 0x81);
	service();
	CHECK_EQ(at(&extra, CV8GATE8_ALL), 0x81);
	ulink_sim_power_cycle(&extra);
	CHECK_EQ(at(&extra, CV8GATE8_ALL), 0);
	pass(1);
	CHECK_EQ(at(&extra, CV8GATE8_ALL), 0x81);
	/* a module without a role for pin 3 isn't taken for one that restarted */
	unsigned long before_n = bus[C].xfers;
	pass(5);
	CHECK_EQ(bus[C].xfers - before_n, 5);
}

/* a parameter both sides change, e.g. an encoder with a value the brain can load */
static const ulink_desc_t knob_params[] = {
	{ 0, 1, ULINK_T_U16, ULINK_P_R | ULINK_P_W | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 999, "knob" },
	{ 1, 1, ULINK_T_TRIGGER, ULINK_P_W, 0, 0, "reset" }
};
static const ulink_contract_t KNOB = { 0x0001, 0x7FFF, knob_params, 2, 0, 0, 0 };
static uint8_t knob_id;
static int fired;
static void load_preset(void) { ulink_brain_set(&b, knob_id, 0, 700); }
static void count_fire(void *user, uint8_t id, uint16_t v) { (void)user; (void)v; fired += id == 1; }

static void test_both_sides(void)
{
	setup();
	module(&extra, &bus[C], &KNOB, 5);
	ulink_link_t knob;
	knob_id = (uint8_t)ulink_brain_plug(&b, &knob, &KNOB);
	CHECK(!ulink_brain_set(&b, knob_id, 1, 1)); /* a trigger makes no sense later */
	ulink_brain_scan(&b);
	ulink_node_set_callbacks(&extra.node, count_fire, NULL, NULL);
	service();
	ulink_node_post(&extra.node, 0, 5);
	ulink_sim_run(&bus[C], 3000);
	before = load_preset; /* while the older value is being read */
	service();
	CHECK_EQ(got_n, 1);
	CHECK_EQ(ulink_brain_get(&b, knob_id, 0), 700);
	service();
	CHECK_EQ(at(&extra, 0), 700);
	/* triggers fire every time, and never again after a restart */
	fired = 0;
	for (int i = 0; i < 3; i++) {
		CHECK(ulink_brain_set(&b, knob_id, 1, 1));
		service();
	}
	CHECK_EQ(fired, 3);
	ulink_sim_power_cycle(&extra);
	ulink_node_set_callbacks(&extra.node, count_fire, NULL, NULL);
	pass(2);
	CHECK_EQ(at(&extra, 0), 700);
	CHECK_EQ(fired, 3);
}

/* timed gates are fired: the same note again is a new gate, and a finished one never comes back */
static uint16_t fire_loaded;
static int notes;
static void fire_stage(void *u, uint8_t id, uint16_t v)
{
	(void)u;
	if (id == GATE16_FIRE)
		fire_loaded = v;
}
static void fire_sync(void *u, uint32_t tick)
{
	(void)u; (void)tick;
	notes += fire_loaded & 1;
	fire_loaded = 0;
}
static void test_fire(void)
{
	setup();
	ulink_brain_scan(&b);
	ulink_node_set_callbacks(&gates.node, NULL, fire_sync, NULL);
	ulink_node_on_stage(&gates.node, fire_stage);
	notes = 0;
	fire_loaded = 0;
	ulink_brain_clock(&b, true, 96, 0);
	service();
	for (int i = 1; i <= 3; i++) {
		CHECK(ulink_brain_set(&b, GATES, GATE16_FIRE, 1));
		service();
		ulink_sim_sync(&bus[A]);
		CHECK_EQ(notes, i);
	}
	/* a damaged frame, later: every value is sent again, but not the notes */
	bus[A].corrupt_req = 1;
	ulink_brain_set(&b, GATES, GATE16_LENGTH, 20);
	service();
	pass(4);
	CHECK_EQ(at(&gates, GATE16_LENGTH), 20);
	ulink_sim_sync(&bus[A]);
	CHECK_EQ(notes, 3);
	/* the song jumps while another gate waits */
	ulink_brain_set(&b, GATES, GATE16_FIRE, 2);
	service();
	ulink_brain_clock(&b, true, 96, 0);
	service();
	ulink_sim_sync(&bus[A]);
	CHECK_EQ(notes, 3);
}

static void test_unplugged(void)
{
	setup();
	ulink_brain_scan(&b);
	service();
	cv.attached = false;
	ulink_brain_set(&b, CV, CV16_OUT, 1);
	ulink_brain_set(&b, GATES, GATE16_ALL, 1);
	service();
	CHECK(b.errors > 0);
	CHECK_EQ(at(&gates, GATE16_ALL), 1); /* the others don't notice */
	pass(8);
	CHECK_EQ(ulink_brain_state(&b, CV), ULINK_LINK_MISSING);
	/* only the background check still talks to it */
	unsigned long before = bus[A].xfers;
	for (int i = 0; i < 20; i++) {
		ulink_brain_set(&b, CV, CV16_OUT, (uint16_t)(100 + i));
		service();
	}
	CHECK_EQ(bus[A].xfers, before);
	/* the cable was loose, the module never lost power */
	cv.attached = true;
	pass(2);
	CHECK_EQ(ulink_brain_state(&b, CV), ULINK_LINK_READY);
	CHECK_EQ(at(&cv, CV16_OUT), 119);
}

/* one write that got no answer */
static void test_nack(void)
{
	setup();
	ulink_brain_scan(&b);
	service();
	ulink_brain_set(&b, CV, CV16_OUT, 42);
	cv.attached = false;
	service();
	cv.attached = true;
	CHECK_EQ(at(&cv, CV16_OUT), 0);
	CHECK_EQ(b.errors, 1);
	service();
	CHECK_EQ(at(&cv, CV16_OUT), 42);
}

static void newer(void) { ulink_brain_set(&b, CV, CV16_OUT, 2222); }
static void test_set_during_transfer(void)
{
	setup();
	ulink_brain_scan(&b);
	service();
	ulink_brain_set(&b, CV, CV16_OUT, 1111);
	during = newer;
	service();
	service();
	CHECK_EQ(at(&cv, CV16_OUT), 2222);
	/* same, and the first write fails: the newer one must not be undone */
	ulink_brain_set(&b, CV, CV16_OUT, 1111);
	cv.attached = false;
	during = newer;
	service();
	cv.attached = true;
	pass(2);
	CHECK_EQ(at(&cv, CV16_OUT), 2222);
}

static void test_queue_full(void)
{
	setup();
	ulink_brain_scan(&b);
	for (int i = 0; i < 100; i++) {
		ulink_node_post(&strip.node, STRIP_BUTTON, (uint16_t)!(i & 1));
		ulink_brain_service(&b, B); /* the application doesn't poll */
	}
	CHECK_EQ(b.drops, 100 - (ULINK_BRAIN_QUEUE - 1));
	CHECK_EQ(ulink_brain_get(&b, STRIP, STRIP_BUTTON), 0); /* get is right anyway */
	service();
	CHECK_EQ(got_n, ULINK_BRAIN_QUEUE - 1);
}

static int read_image(void *src, uint32_t off, uint8_t *buf, uint32_t len)
{
	memcpy(buf, (const uint8_t *)src + off, len);
	return 0;
}

/* firmware from before the LED parameters existed; then an update */
static void test_mismatch_and_flash(void)
{
	setup();
	cv.ngroups = 3;
	ulink_sim_power_cycle(&cv);
	CHECK_EQ(ulink_brain_scan(&b), 3);
	CHECK_EQ(ulink_brain_state(&b, CV), ULINK_LINK_MISMATCH);
	CHECK_EQ(ulink_brain_state(&b, GATES), ULINK_LINK_READY);
	ulink_brain_set(&b, CV, CV16_OUT, 321);
	service();
	pass(4);
	CHECK_EQ(at(&cv, CV16_OUT), 0); /* left alone */

	ulink_image_header_t h = { ULINK_IMAGE_MAGIC, 0x0001, 0x0021, 1, 2, 0, 0, sizeof(image), ulink_crc32(image, sizeof(image)), 0 };
	uint8_t header[ULINK_HEADER_LEN];
	ulink_header_encode(&h, header);
	ulink_brain_clock(&b, true, 96, 0);
	ulink_brain_tick(&b, 40);
	service();
	cv.ngroups = 5;
	CHECK_EQ(ulink_brain_flash(&b, CV, header, read_image, image, NULL, NULL), 0);
	CHECK_EQ(ulink_brain_state(&b, CV), ULINK_LINK_READY);
	CHECK_EQ(cv.node.next_tick, 41);
	service();
	ulink_sim_sync(&bus[A]);
	CHECK_EQ(at(&cv, CV16_OUT), 321);

	/* a module whose update was interrupted sits in its bootloader */
	cv.flash[ULINK_SIM_APP_BASE - ULINK_SIM_FLASH_BASE] = 0;
	ulink_sim_power_cycle(&cv);
	CHECK(cv.in_boot);
	ulink_brain_scan(&b);
	CHECK_EQ(ulink_brain_state(&b, CV), ULINK_LINK_MISMATCH);
	service();
	CHECK_EQ(ulink_brain_flash(&b, CV, header, read_image, image, NULL, NULL), 0);
	CHECK_EQ(ulink_brain_state(&b, CV), ULINK_LINK_READY);
	CHECK_EQ(ulink_brain_flash(&b, EXTRA, header, read_image, image, NULL, NULL), ULINK_E_ARG);
}

static void test_outputs_off(void)
{
	setup();
	ulink_brain_scan(&b);
	ulink_node_set_outputs_off(&gates.node, true);
	pass(3);
	CHECK_EQ(ulink_brain_state(&b, GATES), ULINK_LINK_OUTPUTS_OFF);
	ulink_node_set_outputs_off(&gates.node, false);
	pass(3);
	CHECK_EQ(ulink_brain_state(&b, GATES), ULINK_LINK_READY);
}

/* every contract: legal ids, no overlaps, the mask covers BOOLs and is a clocked BITS16 */
static void test_contracts(void)
{
	const ulink_contract_t *all[] = { &LINK_TRACK_STRIP, &LINK_GATE16, &LINK_CV16, &LINK_CV8GATE8 };
	for (unsigned k = 0; k < sizeof(all) / sizeof(all[0]); k++) {
		const ulink_contract_t *c = all[k];
		for (unsigned j = 0; j < k; j++)
			CHECK(all[j]->module_type != c->module_type);
		uint8_t used[256] = { 0 };
		for (uint8_t g = 0; g < c->nparams; g++)
			for (unsigned i = 0; i < c->params[g].count; i++) {
				CHECK(c->params[g].first_id + i < ULINK_NODE_MAX_PARAMS);
				CHECK_EQ(used[c->params[g].first_id + i]++, 0);
			}
		if (!c->mask_count)
			continue;
		const ulink_desc_t *m = ulink_desc_find(c->params, c->nparams, c->mask_id);
		const ulink_desc_t *s = ulink_desc_find(c->params, c->nparams, c->mask_first);
		CHECK(m && m->type == ULINK_T_BITS16 && (m->flags & ULINK_P_SYNC));
		CHECK(s && s->type == ULINK_T_BOOL && s->count == c->mask_count);
		CHECK_EQ(m->max, c->mask_count == 16 ? 0xFFFF : (1 << c->mask_count) - 1);
	}
}

int main(void)
{
	for (unsigned i = 0; i < sizeof(image); i++)
		image[i] = (uint8_t)(i * 7);
	test_contracts();
	test_find();
	test_frames();
	test_clock();
	test_edge_while_telling();
	test_events();
	test_two_alike_polled();
	test_damaged();
	test_restart();
	test_restart_polled();
	test_fire();
	test_unplugged();
	test_both_sides();
	test_nack();
	test_set_during_transfer();
	test_queue_full();
	test_mismatch_and_flash();
	test_outputs_off();
	CHECK_EQ(max_depth, 1);
	printf("brain: %d checks, %d failures\n", checks, failures);
	return failures != 0;
}

#endif /* !defined(ARDUINO) */
