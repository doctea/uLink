/* host-only: empty in firmware builds that compile this tree */
#if !defined(ARDUINO)

/*
 * ulink::Link (hal/arduino/ULinkArduino.hpp), without any other framework:
 *   1. a brain with a SYNC and an IRQ port, simulated modules
 *   2. a brain and a module, both running this class, on one wire
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "hal/arduino/ULinkArduino.hpp"
#include "modules/track_strip.h"
#include "modules/gate16.h"
#include "modules/cv16.h"
#include <stdio.h>

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* ---- the board ---- */

enum { SYNC_PIN = 15, IRQ_PIN = 16, MOD_PIN3 = 6 };
static ulink_sim_bus_t sim_a, sim_b;
ulink_sim_bus_t *stub_bus = &sim_a;
void (*stub_isr)() = nullptr;
static bool module_wired;    /* part 2: MOD_PIN3 is on the brain's pin 3 */
static uint8_t mode[64], level[64];
static int sync_edges;

void pinMode(uint8_t pin, uint8_t m) { mode[pin] = m; }
void digitalWrite(uint8_t pin, uint8_t v)
{
	bool rise = pin == SYNC_PIN && mode[pin] == OUTPUT && v && !level[pin];
	level[pin] = v;
	if (!rise)
		return;
	sync_edges++;
	if (module_wired) {
		if (stub_isr) stub_isr();
	} else {
		ulink_sim_sync(&sim_a);
	}
}
int digitalRead(uint8_t pin)
{
	if (pin != IRQ_PIN)
		return level[pin];
	if (module_wired)
		return mode[MOD_PIN3] == OUTPUT && !level[MOD_PIN3] ? LOW : HIGH;
	return ulink_sim_host_hal.irq_asserted(&sim_b) ? LOW : HIGH;
}
int analogRead(uint8_t) { return 0; }

struct Change { uint8_t link, param; uint16_t value; };
static Change seen[64], mod_seen[64];
static int seen_n, mod_n;
static void onParam(uint8_t l, uint8_t p, uint16_t v) { if (seen_n < 64) seen[seen_n++] = Change{ l, p, v }; }
static void onModParam(uint8_t l, uint8_t p, uint16_t v) { if (mod_n < 64) mod_seen[mod_n++] = Change{ l, p, v }; }

static void reset()
{
	ulink_sim_bus_init(&sim_a);
	ulink_sim_bus_init(&sim_b);
	memset(mode, 0, sizeof(mode));
	memset(level, 0, sizeof(level));
	seen_n = mod_n = sync_edges = 0;
	stub_isr = nullptr;
	module_wired = false;
}

static uint8_t image[512];
static void simulated(ulink_sim_dev_t *d, ulink_sim_bus_t *bus, const ulink_contract_t &c, uint8_t n)
{
	ulink_identity_t id;
	memset(&id, 0, sizeof(id));
	for (int i = 0; i < ULINK_UID_LEN; i++) id.uid[i] = (uint8_t)(n * 37 + i * 11);
	ulink_sim_dev_module(d, &id, &c);
	ulink_sim_dev_factory_image(d, image, sizeof(image), 1, 0, 0);
	ulink_sim_attach(bus, d);
}

/* ---- 1. brain ---- */

static ulink::Link *brain;
enum { CV, GATES, STRIP };

/* the clock callback of an application */
static void onTick(uint32_t tick)
{
	digitalWrite(SYNC_PIN, HIGH);
	brain->tick(tick);
	brain->setParam(CV, CV16_OUT + 3, (uint16_t)(100 * (tick + 1)));
	brain->setParam(GATES, GATE16_ALL, tick & 1 ? 0 : 0xFFFF);
	digitalWrite(SYNC_PIN, LOW);
}

static ulink_sim_dev_t cv, gates, strip;

static void test_brain()
{
	reset();
	simulated(&cv, &sim_a, LINK_CV16, 1);
	simulated(&gates, &sim_a, LINK_GATE16, 2);
	simulated(&strip, &sim_b, LINK_TRACK_STRIP, 3);
	TwoWire wire_a(&sim_a), wire_b(&sim_b);
	static ulink::Link link;
	brain = &link;

	link.run(); /* harmless before init */
	link.service();
	CHECK(!link.init());
	CHECK(link.getParam(0, 0) == 0 && !link.setParam(0, 0, 0));
	CHECK(link.addBus(nullptr) == -1);
	CHECK(link.addBus(&wire_a, SYNC_PIN, LINK_SYNC) == 0);
	CHECK(mode[SYNC_PIN] == OUTPUT && level[SYNC_PIN] == 0 && sync_edges == 0);
	CHECK(link.addBus(&wire_b, IRQ_PIN, LINK_IRQ) == 1);
	CHECK(link.plug(LINK_CV16) == CV);
	CHECK(link.plug(LINK_GATE16) == GATES);
	CHECK(link.plug(LINK_TRACK_STRIP) == STRIP);
	link.setCallback(onParam);
	CHECK(link.setParam(CV, CV16_RANGE + 3, 2));
	CHECK(!link.beModule(&wire_a, 1, LINK_CV16)); /* one or the other */
	CHECK(link.init());
	CHECK(!link.init());
	CHECK(link.plug(LINK_CV16) == -1);
	CHECK(link.state(CV) == ULINK_LINK_READY && link.state(STRIP) == ULINK_LINK_READY);
	link.run();
	CHECK(ulink_node_value(&cv.node, CV16_RANGE + 3) == 2);

	/* a button, with the time it was pressed */
	ulink_sim_run(&sim_b, (uint32_t)(sim_a.now_us - sim_b.now_us));
	uint32_t t = micros();
	ulink_node_post(&strip.node, STRIP_BUTTON + 5, 1);
	CHECK(digitalRead(IRQ_PIN) == LOW);
	delay(3);
	link.run();
	CHECK(seen_n == 1 && seen[0].link == STRIP && seen[0].param == STRIP_BUTTON + 5 && seen[0].value == 1);
	CHECK(link.getParam(STRIP, STRIP_BUTTON + 5) == 1);
	CHECK((int32_t)(link.eventTime() - t) < 200 && (int32_t)(t - link.eventTime()) < 200);
	CHECK(digitalRead(IRQ_PIN) == HIGH);

	/* a song: tick 0 is right, everything changes on the edge, never before */
	link.clock(true, 96, 0);
	link.setParam(CV, CV16_OUT + 3, 50);
	link.setParam(GATES, GATE16_ALL, 0x000F);
	link.service();
	CHECK(ulink_node_value(&cv.node, CV16_OUT + 3) == 0);
	for (uint32_t tick = 0; tick < 200; tick++) {
		uint16_t was = ulink_node_value(&cv.node, CV16_OUT + 3);
		link.run();
		delay(1);
		link.run();
		CHECK(ulink_node_value(&cv.node, CV16_OUT + 3) == was);
		onTick(tick);
		CHECK(ulink_node_value(&cv.node, CV16_OUT + 3) == (tick ? 100 * tick : 50));
		CHECK(ulink_node_value(&gates.node, GATE16_ALL) == (tick == 0 ? 0x000F : tick & 1 ? 0xFFFF : 0));
		CHECK(gates.node.next_tick == tick + 1);
	}
	CHECK(sync_edges == 200);
	link.clock(false);
	link.setParam(GATES, GATE16_ALL, 0x1234);
	link.run();
	CHECK(ulink_node_value(&gates.node, GATE16_ALL) == 0x1234);
	CHECK(link.errors() == 0 && link.drops() == 0);
	CHECK(link.scan() == 3);
	CHECK(!cv.line_abuse && !gates.line_abuse && !strip.line_abuse);
}

/* ---- 2. both ends ---- */

static uint16_t loaded, out;
static uint32_t fired_at;
static void onLoad(uint8_t param, uint16_t value) { if (param == GATE16_ALL) loaded = value; }
static void onFire(uint32_t tick) { out = loaded; fired_at = tick; }

static void both(ulink::Link &b, ulink::Link &m, uint32_t ms)
{
	for (uint32_t i = 0; i < ms; i++) {
		delay(1);
		b.run();
		m.run();
	}
}

static ulink::Link *mod;
static void modLoop() { mod->run(); }
static void test_strip_module()
{
	reset();
	module_wired = true;
	TwoWire wb(&sim_b), wm;
	wb.connect(&wm, modLoop);
	static ulink::Link b, m;
	mod = &m;
	static const uint8_t uid[12] = { 9, 8, 7, 6, 5, 4, 3, 2, 1, 0, 1, 2 };

	CHECK(!m.beModule(nullptr, MOD_PIN3, LINK_TRACK_STRIP));
	CHECK(m.beModule(&wm, MOD_PIN3, LINK_TRACK_STRIP));
	CHECK(m.addBus(&wm) == -1 && m.plug(LINK_CV16) == -1);
	m.setUid(uid);
	m.setCallback(onModParam);
	CHECK(!m.setParam(LINK_BRAIN, STRIP_BUTTON, 1)); /* before init */
	CHECK(m.init());
	CHECK(m.state(LINK_BRAIN) == ULINK_LINK_MISSING);
	CHECK(mode[MOD_PIN3] == INPUT);

	CHECK(b.addBus(&wb, IRQ_PIN, LINK_IRQ) == 0);
	CHECK(b.plug(LINK_TRACK_STRIP) == 0);
	b.setCallback(onParam);
	b.setParam(0, STRIP_LED + 23, 77);
	CHECK(b.init());
	both(b, m, 5);
	CHECK(b.state(0) == ULINK_LINK_READY && m.state(LINK_BRAIN) == ULINK_LINK_READY);
	CHECK(mod_n == 1 && mod_seen[0].link == LINK_BRAIN && mod_seen[0].param == STRIP_LED + 23 && mod_seen[0].value == 77);
	CHECK(m.getParam(LINK_BRAIN, STRIP_LED + 23) == 77);

	/* module to brain */
	CHECK(!m.setParam(1, STRIP_BUTTON, 1));                /* its only link is the brain */
	CHECK(!m.setParam(LINK_BRAIN, STRIP_BUTTON, 2));       /* out of range */
	CHECK(!m.setParam(LINK_BRAIN, STRIP_BUTTON + 24, 1));  /* not in the contract */
	CHECK(m.setParam(LINK_BRAIN, STRIP_BUTTON + 2, 1));
	CHECK(digitalRead(IRQ_PIN) == LOW);
	both(b, m, 2);
	CHECK(digitalRead(IRQ_PIN) == HIGH);
	CHECK(seen_n == 1 && seen[0].link == 0 && seen[0].param == STRIP_BUTTON + 2 && seen[0].value == 1);

	m.setOutputsOff(true);
	both(b, m, 110);
	CHECK(b.state(0) == ULINK_LINK_OUTPUTS_OFF);
	wm.end(); /* unplugged */
	both(b, m, 400);
	CHECK(b.state(0) == ULINK_LINK_MISSING);
}

static void test_gate_module()
{
	reset();
	module_wired = true;
	TwoWire wb(&sim_a), wm;
	wb.connect(&wm, modLoop);
	static ulink::Link b, m;
	mod = &m;
	static const uint8_t uid[12] = { 1, 8, 7, 6, 5, 4, 3, 2, 1, 0, 1, 2 };
	m.beModule(&wm, MOD_PIN3, LINK_GATE16);
	m.setUid(uid);
	m.setCallback(onModParam);
	m.setLoadCallback(onLoad);
	m.setFireCallback(onFire);
	CHECK(m.init());
	b.addBus(&wb, SYNC_PIN, LINK_SYNC);
	b.plug(LINK_GATE16);
	CHECK(b.init());
	both(b, m, 2);
	CHECK(b.state(0) == ULINK_LINK_READY);
	loaded = out = 0;

	b.clock(true, 96, 40);
	b.setParam(0, GATE16_ALL, 0x0F0F);
	b.service();
	m.run();
	CHECK(loaded == 0x0F0F && out == 0);
	digitalWrite(SYNC_PIN, HIGH);
	CHECK(out == 0x0F0F && fired_at == 40);
	digitalWrite(SYNC_PIN, LOW);
	m.run();
	CHECK(mod_n == 0); /* loaded and fired already */
	/* a live gate: the ordinary callback, with the mask as it is now */
	b.setParam(0, GATE16_GATE + 15, 1);
	both(b, m, 1);
	CHECK(mod_n == 1 && mod_seen[0].param == GATE16_ALL && mod_seen[0].value == 0x8F0F);
}

int main()
{
	test_brain();
	test_strip_module();
	test_gate_module();
	printf("ulink::Link: %d checks, %d failures\n", checks, failures);
	return failures != 0;
}

#endif
