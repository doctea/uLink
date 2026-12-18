/* host-only (tests / simulator): empty in Arduino and PlatformIO builds, where a
 * firmware tree that includes this repo as a submodule compiles every source file */
#if !defined(ARDUINO)

/*
 * uCtrl link module end to end on the uLink bus simulator.
 *
 * The real uCtrl.cpp, din, dout, ain and link sources run against stub Arduino
 * headers; TwoWire talks to simulated PY32 nodes running the real uLink node
 * code. What an app sees (port numbers, callbacks, getDataRaw, dout writes)
 * is checked against what the nodes see.
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "uCtrl.h"
#include <stdio.h>

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_EQ(a, b) do { long _a = (long)(a), _b = (long)(b); checks++; if (_a != _b) { failures++; \
	printf("  FAIL %s:%d: %s == %s (%ld != %ld)\n", __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)

// ---- stubs state ----
static ulink_sim_bus_t sim;
ulink_sim_bus_t *stub_bus = &sim;
int stub_irq_pin = 5;
int stub_pin_level[64];
TwoWire Wire;

int digitalRead(uint8_t pin)
{
	if (pin == stub_irq_pin) {
		for (int i = 0; i < sim.ndev; i++)
			if (sim.dev[i]->attached && sim.dev[i]->irq)
				return LOW;
		return HIGH;
	}
	return pin < 64 ? (stub_pin_level[pin] ? LOW : HIGH) : HIGH; // level 1 = pressed (pull-up)
}

void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}
int analogRead(uint8_t) { return 0; }

// ---- simulated modules ----
static const ulink_desc_t strip_groups[] = {
	{ 0, 24, ULINK_T_BOOL, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1, "button" },
	{ 32, 24, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 255, "led" },
};
// a cv module with knobs (ain) and a clock input no plug claims (raw)
static const ulink_desc_t cv_groups[] = {
	{ 0, 4, ULINK_T_S16, ULINK_P_R | ULINK_P_W | ULINK_P_LATCHED, 0, 4095, "cv" },
	{ 16, 4, ULINK_T_U16, ULINK_P_R | ULINK_P_NOTIFY, 0, 1023, "knob" },
	{ 30, 1, ULINK_T_TRIGGER, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1, "clock" },
};
static const ulink_desc_t gate_groups[] = {
	{ 0, 4, ULINK_T_BOOL, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1, "trig" },
};

static ulink_sim_dev_t strip[2], cv, gate;
static uint8_t image[512];

static void make(ulink_sim_dev_t *d, uint16_t type, uint32_t n, const ulink_desc_t *g, uint8_t ng)
{
	ulink_identity_t id;
	memset(&id, 0, sizeof(id));
	id.vendor = 0x0001;
	id.module_type = type;
	id.hw_rev = 1;
	for (int i = 0; i < ULINK_UID_LEN; i++)
		id.uid[i] = (uint8_t)(n * 37 + i * 11);
	ulink_sim_dev_init(d, &id, g, ng);
	ulink_sim_dev_factory_image(d, image, sizeof(image), 1, 0, 0);
}

// node device behind a plug: matched by uid against the brain's node table
static ulink_sim_dev_t *dev_of(uint32_t module, uint8_t nth)
{
	int8_t n = uCtrl.link->find(module, nth);
	if (n < 0)
		return nullptr;
	const ulink_host_node_t &hn = uCtrl.link->host(0)->node((uint8_t)n);
	ulink_sim_dev_t *all[] = { &strip[0], &strip[1], &cv, &gate };
	for (ulink_sim_dev_t *d : all)
		if (d->attached && memcmp(d->ident.uid, hn.id.uid, ULINK_UID_LEN) == 0)
			return d;
	return nullptr;
}

// ---- app callbacks ----
struct Log { int n; uint8_t port[64]; uint16_t value[64]; uint32_t t[64]; };
static Log din_log, ain_log, raw_log;
static uint8_t raw_node[64];

static void onDin(uint8_t port, uint16_t value)
{
	if (din_log.n < 64) {
		din_log.port[din_log.n] = port;
		din_log.value[din_log.n] = value;
		din_log.t[din_log.n] = uCtrl.link->eventTime();
		din_log.n++;
	}
}
static void onAin(uint8_t port, uint16_t value)
{
	if (ain_log.n < 64) {
		ain_log.port[ain_log.n] = port;
		ain_log.value[ain_log.n++] = value;
	}
}
static void onRaw(uint8_t bus, uint8_t node, uint8_t id, uint16_t value)
{
	(void)bus;
	if (raw_log.n < 64) {
		raw_node[raw_log.n] = node;
		raw_log.port[raw_log.n] = id;
		raw_log.value[raw_log.n++] = value;
	}
}

static void runFor(uint32_t ms)
{
	for (uint32_t i = 0; i < ms; i++) {
		ulink_sim_run(&sim, 1000);
		uCtrl.run();
	}
}

// local layout: 1 din pin, no local ain or dout
#define LOCAL_DIN	1
#define LOCAL_AIN	0

int main()
{
	ulink_sim_bus_init(&sim);
	make(&strip[0], 0x0010, 1, strip_groups, 2);
	make(&strip[1], 0x0010, 2, strip_groups, 2);
	make(&cv, 0x0021, 3, cv_groups, 3);
	make(&gate, 0x0020, 4, gate_groups, 1);
	ulink_sim_attach(&sim, &strip[0]);
	ulink_sim_attach(&sim, &strip[1]);
	ulink_sim_attach(&sim, &cv);
	// gate is hot plugged later

	// ---- the port file of an app ----
	CHECK_EQ(uCtrl.initLink(&Wire, (int8_t)stub_irq_pin), 0);
	uCtrl.initDin();
	uCtrl.din->plug(7);                                              // port 0
	CHECK(uCtrl.din->plugLink(LINK_TRACK_STRIP, 24));                // 1..24
	CHECK(uCtrl.din->plugLink(LINK_TRACK_STRIP, 24, 0, 1));          // 25..48 (second strip)
	CHECK(uCtrl.din->plugLink(LINK_GATE16, 4));                      // 49..52, not plugged yet
	uCtrl.initDout();
	CHECK(uCtrl.dout->plugLink(LINK_TRACK_STRIP, 24, 32));           // 0..23 leds
	CHECK(uCtrl.dout->plugLink(LINK_CV16, 4, 0));                    // 24..27 cv (latched)
	uCtrl.initAin();
	CHECK(uCtrl.ain->plugLink(LINK_CV16, 4, 16));                    // 0..3 knobs
	CHECK(!uCtrl.din->plugLink(LINK_TRACK_STRIP, 33));               // > one SET
	uCtrl.din->setCallback(onDin);
	uCtrl.ain->setCallback(onAin);
	uCtrl.link->setCallback(onRaw);
	uCtrl.init();

	printf("ports\n");
	CHECK_EQ(uCtrl.din->sizeOf(), LOCAL_DIN + 24 + 24 + 4);
	CHECK_EQ(uCtrl.dout->sizeOf(), 28);
	CHECK_EQ(uCtrl.ain->sizeOf(), 4);
	CHECK_EQ(uCtrl.getDigitalPorts(), 53);
	CHECK(uCtrl.link->find(LINK_TRACK_STRIP, 0) >= 0);
	CHECK(uCtrl.link->find(LINK_TRACK_STRIP, 1) >= 0);
	CHECK(uCtrl.link->find(LINK_GATE16) < 0);
	ulink_sim_dev_t *s0 = dev_of(LINK_TRACK_STRIP, 0);
	ulink_sim_dev_t *s1 = dev_of(LINK_TRACK_STRIP, 1);
	CHECK(s0 != nullptr && s1 != nullptr && s0 != s1);
	CHECK_EQ(uCtrl.din->getDataRaw(0), 0);                          // local pin released

	printf("buttons -> din callback\n");
	ulink_node_post(&s0->node, 5, 1);
	uint32_t t_press = micros();
	ulink_node_post(&s1->node, 0, 1);
	runFor(2);
	CHECK_EQ(din_log.n, 2);
	CHECK_EQ(din_log.port[0], LOCAL_DIN + 5);
	CHECK_EQ(din_log.value[0], 1);
	CHECK_EQ(din_log.port[1], LOCAL_DIN + 24);
	CHECK(din_log.t[0] <= micros() && t_press - din_log.t[0] < 200); // edge time, 100 us ticks
	CHECK_EQ(uCtrl.din->getDataRaw(LOCAL_DIN + 5), 1);
	CHECK_EQ(uCtrl.din->getDataRaw(LOCAL_DIN + 6), 0);
	CHECK_EQ(uCtrl.din->getDataRaw(LOCAL_DIN + 24), 1);
	CHECK_EQ(uCtrl.din->getDataRaw(49), -1);                        // module missing
	CHECK_EQ(uCtrl.din->getData(LOCAL_DIN + 5), -1);                // events only
	ulink_node_post(&s0->node, 5, 0);
	runFor(2);
	CHECK_EQ(din_log.n, 3);
	CHECK_EQ(din_log.value[2], 0);
	CHECK_EQ(uCtrl.din->getDataRaw(LOCAL_DIN + 5), 0);

	printf("burst of 20 presses survives a corrupted read\n");
	din_log.n = 0;
	for (int i = 0; i < 10; i++)
		ulink_node_post(&s0->node, (uint8_t)(10 + i), 1);
	sim.corrupt_resp = 1;
	runFor(5);
	for (int i = 0; i < 10; i++)
		ulink_node_post(&s0->node, (uint8_t)(10 + i), 0);
	runFor(5);
	CHECK_EQ(din_log.n, 20);
	bool ordered = true;
	for (int i = 0; i < 10 && din_log.n == 20; i++)
		ordered = ordered && din_log.port[i] == LOCAL_DIN + 10 + i && din_log.value[i] == 1 && din_log.value[10 + i] == 0;
	CHECK(ordered);

	printf("dout -> leds\n");
	uint32_t x0 = sim.xfers;
	uCtrl.dout->write(3, 1);
	uCtrl.dout->write(4, 128);
	uCtrl.dout->write(5, 1);
	uCtrl.dout->write(5, 0);
	runFor(1);
	CHECK_EQ(ulink_node_value(&s0->node, 32 + 3), 255);            // 1 -> descriptor max
	CHECK_EQ(ulink_node_value(&s0->node, 32 + 4), 128);            // brightness passes through
	CHECK_EQ(ulink_node_value(&s0->node, 32 + 5), 0);
	CHECK(sim.xfers - x0 <= 2);                                    // one SET for the plug
	x0 = sim.xfers;
	runFor(3);
	CHECK_EQ(sim.xfers, x0);                                       // idle bus stays silent
	uCtrl.dout->writeAll(1);
	runFor(1);
	bool all_on = true;
	for (int i = 0; i < 24; i++)
		all_on = all_on && ulink_node_value(&s0->node, (uint8_t)(32 + i)) == 255;
	CHECK(all_on);

	printf("latched cv: auto LATCH after the flush\n");
	uCtrl.dout->write(24, 200);
	runFor(1);
	CHECK_EQ(ulink_node_value(&cv.node, 0), 200);
	uCtrl.link->setAutoLatch(false);
	uint16_t live = ulink_node_value(&cv.node, 1);                // writeAll(1) above: max
	uCtrl.dout->write(25, 77);
	runFor(1);
	CHECK_EQ(ulink_node_value(&cv.node, 1), live);                  // staged, not live
	CHECK_EQ(uCtrl.link->latch(), 0);
	CHECK_EQ(ulink_node_value(&cv.node, 1), 77);
	uCtrl.link->setAutoLatch(true);

	printf("knobs -> ain callback, scaled to the adc range\n");
	ulink_node_post(&cv.node, 17, 1023);
	ulink_node_post(&cv.node, 16, 0);
	runFor(1);
	CHECK_EQ(ain_log.n, 1);                                         // 16 was already 0: no event
	CHECK_EQ(ain_log.port[0], LOCAL_AIN + 1);
	CHECK_EQ(ain_log.value[0], 1024);                               // ADC_RESOLUTION on this host
	ulink_node_post(&cv.node, 18, 511);
	runFor(1);
	CHECK_EQ(ain_log.value[1], 511 * 1024 / 1023);

	printf("unclaimed event -> link callback\n");
	ulink_node_post(&cv.node, 30, 1);
	runFor(1);
	CHECK_EQ(raw_log.n, 1);
	CHECK_EQ(raw_log.port[0], 30);
	CHECK_EQ(raw_node[0], uCtrl.link->find(LINK_CV16));

	printf("hot plug + rescan keeps port numbers\n");
	ulink_sim_attach(&sim, &gate);
	CHECK(uCtrl.link->rescan() >= 4);
	CHECK(uCtrl.link->find(LINK_GATE16) >= 0);
	CHECK(dev_of(LINK_TRACK_STRIP, 0) == s0);                     // nodes keep their slot
	din_log.n = 0;
	ulink_node_post(&gate.node, 2, 1);
	ulink_node_post(&s0->node, 1, 1);
	runFor(2);
	CHECK_EQ(din_log.n, 2);
	CHECK_EQ(din_log.port[0] == 51 || din_log.port[1] == 51, 1);
	CHECK_EQ(din_log.port[0] == LOCAL_DIN + 1 || din_log.port[1] == LOCAL_DIN + 1, 1);
	CHECK_EQ(uCtrl.din->getDataRaw(51), 1);
	CHECK_EQ(uCtrl.dout->sizeOf(), 28);

	printf("module reset: outputs are resent\n");
	ulink_sim_power_cycle(s0);                                      // loses led state
	CHECK_EQ(ulink_node_value(&s0->node, 32 + 3), 0);
	uCtrl.link->rescan();
	runFor(1);
	CHECK_EQ(ulink_node_value(&s0->node, 32 + 3), 255);

	CHECK_EQ(uCtrl.link->drops(), 0);
	printf("%d checks, %d failures, %u link errors\n", checks, failures, (unsigned)uCtrl.link->errors());
	return failures ? 1 : 0;
}

#endif /* !defined(ARDUINO) */
