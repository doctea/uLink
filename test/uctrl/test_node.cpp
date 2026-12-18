/* host-only (tests / simulator): empty in Arduino and PlatformIO builds, where a
 * firmware tree that includes this repo as a submodule compiles every source file */
#if !defined(ARDUINO)

/*
 * uCtrl as a uLink expander, end to end on the host.
 *
 * The real uCtrl.cpp, din, dout, ain and link sources run as an expander
 * (initLinkNode + exportDin/Dout/Ain + param). The test plays the brain with
 * the uLink C host talking to the Wire stub in target mode, and drives the
 * expander like its firmware would: the 250 us uCtrlHandler() and run() loop.
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "uCtrl.h"
#include <stdio.h>

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_EQ(a, b) do { long _a = (long)(a), _b = (long)(b); checks++; if (_a != _b) { failures++; \
	printf("  FAIL %s:%d: %s == %s (%ld != %ld)\n", __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)

// ---- stubs state: the expander's pins ----
static ulink_sim_bus_t clock_only; // time base only, no simulated nodes here
ulink_sim_bus_t *stub_bus = &clock_only;
int stub_irq_pin = 9;
int stub_pin_level[64];		// inputs: 1 = pressed (pull-up)
static int pin_mode[64], pin_out[64], adc[64];
TwoWire Wire;

void pinMode(uint8_t pin, uint8_t mode) { if (pin < 64) pin_mode[pin] = mode; }
void digitalWrite(uint8_t pin, uint8_t level) { if (pin < 64) pin_out[pin] = level; }
int digitalRead(uint8_t pin) { return pin < 64 && stub_pin_level[pin] ? LOW : HIGH; }
int analogRead(uint8_t pin) { return pin < 64 ? adc[pin] : 0; }

// open drain IRQ: asserted while the expander drives it low
static bool irqLow() { return pin_mode[stub_irq_pin] == OUTPUT && pin_out[stub_irq_pin] == LOW; }

// ---- the expander firmware loop ----
static uint32_t ticks;
static void expanderRun(uint32_t us)
{
	for (uint32_t t = 0; t < us; t += 250) {
		clock_only.now_us += 250;
		uCtrlHandler();				// the 250 us timer ISR
		if (++ticks % 4 == 0)
			uCtrl.run();			// loop()
	}
}

// ---- the brain: uLink host on the Wire target ----
static int h_xfer(void *ctx, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
	(void)ctx;
	clock_only.now_us += 10 + (uint64_t)(1 + wn + rn) * 9 * 25 / 10; // ~400 kHz
	int res = Wire.targetXfer(addr, w, wn, r, rn);
	uCtrl.run(); // the expander's main loop runs between transactions
	return res;
}
static uint32_t h_micros(void *) { return (uint32_t)clock_only.now_us; }
static void h_delay(void *, uint32_t ms) { expanderRun(ms * 1000); }
static bool h_irq(void *) { return irqLow(); }
static const ulink_host_hal_t brain_hal = { h_xfer, h_micros, h_delay, h_irq };

static ulink_host_node_t nodes[4];
static ulink_host_t brain;

struct Ev { int n; uint8_t id[32]; uint16_t value[32]; };
static Ev ev;
static void onEvent(void *, uint8_t, uint8_t id, uint16_t value, uint32_t)
{
	if (ev.n < 32) { ev.id[ev.n] = id; ev.value[ev.n++] = value; }
}

static int writes, last_write_id, last_write_value;
static void onWrite(uint8_t id, uint16_t value) { writes++; last_write_id = id; last_write_value = value; }

static int app_din;
static void onDin(uint8_t, uint16_t) { app_din++; }

int main()
{
	ulink_sim_bus_init(&clock_only);
	const uint8_t uid[ULINK_UID_LEN] = { 0x50, 0x59, 0x33, 0x32, 1, 2, 3, 4, 5, 6, 7, 8 };

	// ---- expander port file ----
	CHECK(uCtrl.initLinkNode(&Wire, (int8_t)stub_irq_pin, LINK_TRACK_STRIP, 2, 1, 4, 0));
	CHECK_EQ(uCtrl.initLink(&Wire, 5), -1);         // one role per board
	uCtrl.link->setUid(uid);
	uCtrl.initDin();
	uCtrl.din->plug(2);                             // buttons: ports 0..2
	uCtrl.din->plug(3);
	uCtrl.din->plug(4);
	uCtrl.din->setCallback(onDin);                  // the expander app still sees its ports
	uCtrl.initDout();
	uCtrl.dout->plug(10);                           // leds: ports 0..1
	uCtrl.dout->plug(11);
	uCtrl.initAin();
	uCtrl.ain->plug(20);                            // pot: port 0
	CHECK(uCtrl.link->exportDin(0));
	CHECK(uCtrl.link->exportDout(32));
	CHECK(uCtrl.link->exportAin(16));
	CHECK(uCtrl.link->param(40, 2, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 1000, "lfo"));
	CHECK(uCtrl.link->param(48, 1, ULINK_T_U16, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 100, "rate"));
	CHECK(!uCtrl.link->param(41, 1, ULINK_T_U16, ULINK_P_W, 0, 1, "dup"));    // overlaps lfo
	CHECK(!uCtrl.link->param(60, 8, ULINK_T_U16, ULINK_P_W, 0, 1, "big"));    // ids >= 64
	uCtrl.link->setWriteCallback(onWrite);
	uCtrl.init();
	CHECK_EQ(uCtrl.link->exported(uctrl::module::LINK_DIN), 3);
	CHECK_EQ(uCtrl.link->exported(uctrl::module::LINK_DOUT), 2);
	CHECK_EQ(uCtrl.link->exported(uctrl::module::LINK_AIN), 1);
	CHECK(ulink_is_dyn_addr(Wire.targetAddress()));  // answering, not yet assigned

	printf("brain enumerates the expander\n");
	ulink_host_init(&brain, &brain_hal, nullptr, nodes, 4);
	ulink_host_on_event(&brain, onEvent, nullptr);
	CHECK_EQ(ulink_host_enumerate(&brain), 1);
	CHECK(ulink_is_assigned_addr(Wire.targetAddress()));
	CHECK_EQ(nodes[0].addr, Wire.targetAddress());
	CHECK_EQ(nodes[0].id.vendor, 0x0001);
	CHECK_EQ(nodes[0].id.module_type, 0x0010);
	CHECK_EQ(nodes[0].id.hw_rev, 2);
	CHECK_EQ(nodes[0].id.fw_minor, 4);
	CHECK(memcmp(nodes[0].id.uid, uid, ULINK_UID_LEN) == 0);
	CHECK_EQ(nodes[0].id.groups, 5);
	CHECK(nodes[0].id.caps & ULINK_CAP_IRQ);

	printf("descriptors describe the exported ports\n");
	ulink_desc_t d;
	bool seen[5] = { false, false, false, false, false };
	for (uint8_t g = 0; g < 5; g++) {
		CHECK_EQ(ulink_host_desc(&brain, 0, g, &d), 0);
		if (!strncmp(d.name, "din", 8)) { seen[0] = true; CHECK_EQ(d.first_id, 0); CHECK_EQ(d.count, 3); CHECK(d.flags & ULINK_P_NOTIFY); }
		if (!strncmp(d.name, "dout", 8)) { seen[1] = true; CHECK_EQ(d.first_id, 32); CHECK_EQ(d.count, 2); CHECK(d.flags & ULINK_P_W); }
		if (!strncmp(d.name, "ain", 8)) { seen[2] = true; CHECK_EQ(d.first_id, 16); CHECK_EQ(d.max, 1024); }
		if (!strncmp(d.name, "lfo", 8)) { seen[3] = true; CHECK_EQ(d.max, 1000); }
		if (!strncmp(d.name, "rate", 8)) seen[4] = true;
	}
	CHECK(seen[0] && seen[1] && seen[2] && seen[3] && seen[4]);

	printf("button press: IRQ, event to the brain, local callback too\n");
	expanderRun(5000);
	CHECK(!irqLow());
	stub_pin_level[3] = 1;                          // port 1 pressed
	expanderRun(5000);                              // din scan every 2 ms, loop every 1 ms
	CHECK(irqLow());
	CHECK_EQ(app_din, 1);
	ev.n = 0;
	ulink_host_service(&brain);
	CHECK_EQ(ev.n, 1);
	CHECK_EQ(ev.id[0], 1);
	CHECK_EQ(ev.value[0], 1);
	CHECK(!irqLow());                               // queue drained: line released
	stub_pin_level[3] = 0;
	expanderRun(5000);
	ulink_host_service(&brain);
	CHECK_EQ(ev.n, 2);
	CHECK_EQ(ev.value[1], 0);

	printf("brain writes a led: dout port\n");
	uint16_t on = 1;
	CHECK_EQ(ulink_host_set_checked(&brain, 0, 33, &on, 1), 0);
	expanderRun(1000);
	CHECK_EQ(pin_out[11], HIGH);
	CHECK_EQ(pin_out[10], LOW);
	uint16_t two[2] = { 1, 0 };
	CHECK_EQ(ulink_host_set(&brain, 0, 32, two, 2), 0);
	expanderRun(1000);
	CHECK_EQ(pin_out[10], HIGH);
	CHECK_EQ(pin_out[11], LOW);

	printf("custom params: write callback, value(), post()\n");
	uint16_t rate = 500;
	CHECK_EQ(ulink_host_set_checked(&brain, 0, 41, &rate, 1), 0);
	expanderRun(1000);
	CHECK_EQ(writes, 1);
	CHECK_EQ(last_write_id, 41);
	CHECK_EQ(last_write_value, 500);
	CHECK_EQ(uCtrl.link->value(41), 500);
	rate = 1001;
	CHECK_EQ(ulink_host_set_checked(&brain, 0, 41, &rate, 1), ULINK_BAD_ARG); // range from param()
	ev.n = 0;
	uCtrl.link->post(48, 42);
	ulink_host_service(&brain);
	CHECK_EQ(ev.n, 1);
	CHECK_EQ(ev.id[0], 48);
	CHECK_EQ(ev.value[0], 42);

	printf("pot: ain event to the brain\n");
	ev.n = 0;
	adc[20] = 800;
	expanderRun(20000);
	ulink_host_service(&brain);
	CHECK(ev.n >= 1);
	CHECK_EQ(ev.n ? ev.id[ev.n - 1] : -1, 16);
	CHECK_EQ(ev.n ? ev.value[ev.n - 1] : -1, 800);

	printf("%d checks, %d failures\n", checks, failures);
	return failures ? 1 : 0;
}

#endif /* !defined(ARDUINO) */
