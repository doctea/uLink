/* host-only: empty in firmware builds that compile this tree */
#if !defined(ARDUINO)

/*
 * uCtrl.link in both roles. What uLink itself does is tested in ../test_brain.c and
 * ../arduino: this only shows that uCtrl passes everything on, next to its local ports.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#include "uCtrl.h"
#include <stdio.h>

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

enum { SYNC_PIN = 15, IRQ_PIN = 16, BUTTON_PIN = 4, MOD_PIN3 = 6 };
static ulink_sim_bus_t sim_a, sim_b;
ulink_sim_bus_t *stub_bus = &sim_a;
void (*stub_isr)() = nullptr;
static uint8_t level[64];
static bool button_down;

void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t v)
{
	if (pin == SYNC_PIN && v && !level[pin])
		ulink_sim_sync(&sim_a);
	level[pin] = v;
}
int digitalRead(uint8_t pin)
{
	if (pin == IRQ_PIN)
		return ulink_sim_host_hal.irq_asserted(&sim_b) ? LOW : HIGH;
	return pin == BUTTON_PIN ? (button_down ? LOW : HIGH) : level[pin];
}
int analogRead(uint8_t) { return 0; }

static void run_ms(int ms)
{
	for (int i = 0; i < ms * 4; i++) {
		stub_bus->now_us += 250;
		uCtrlHandler();
		uCtrl.run();
	}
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

static int din_n, link_n;
static uint8_t link_id, link_param;
static uint16_t link_value;

#if !defined(TEST_MODULE)

enum { CV, GATES, STRIP };
static ulink_sim_dev_t cv, gates, strip;
static TwoWire wire_a(&sim_a), wire_b(&sim_b);

static void onDin(uint8_t, uint16_t value)
{
	din_n++;
	uCtrl.link->setParam(STRIP, STRIP_LED + 2, value ? 255 : 0); /* a local button, a remote LED */
}
static void onParam(uint8_t link, uint8_t param, uint16_t value)
{
	link_n++;
	link_id = link;
	link_param = param;
	link_value = value;
}

int main()
{
	ulink_sim_bus_init(&sim_a);
	ulink_sim_bus_init(&sim_b);
	simulated(&cv, &sim_a, LINK_CV16, 1);
	simulated(&gates, &sim_a, LINK_GATE16, 2);
	simulated(&strip, &sim_b, LINK_TRACK_STRIP, 3);

	uCtrl.initDin();
	uCtrl.din->plug(BUTTON_PIN);
	uCtrl.din->setCallback(onDin);
	CHECK(uCtrl.initLink());
	CHECK(uCtrl.link->addBus(&wire_a, SYNC_PIN, LINK_SYNC) == 0);
	CHECK(uCtrl.link->addBus(&wire_b, IRQ_PIN, LINK_IRQ) == 1);
	CHECK(uCtrl.link->plug(LINK_CV16) == CV);
	CHECK(uCtrl.link->plug(LINK_GATE16) == GATES);
	CHECK(uCtrl.link->plug(LINK_TRACK_STRIP) == STRIP);
	uCtrl.link->setCallback(onParam);
	uCtrl.init();
	CHECK(uCtrl.link->state(CV) == ULINK_LINK_READY && uCtrl.link->state(STRIP) == ULINK_LINK_READY);
	CHECK(uCtrl.getDigitalPorts() == 1); /* remote modules are no din ports */
	run_ms(20);
	CHECK(din_n == 0 && link_n == 0);

	button_down = true;
	run_ms(50);
	CHECK(din_n == 1); /* the local driver as ever */
	CHECK(ulink_node_value(&strip.node, STRIP_LED + 2) == 255);
	CHECK(link_n == 0);

	ulink_node_post(&strip.node, STRIP_BUTTON + 7, 1);
	run_ms(5);
	CHECK(link_n == 1 && link_id == STRIP && link_param == STRIP_BUTTON + 7 && link_value == 1);
	CHECK(uCtrl.link->getParam(STRIP, STRIP_BUTTON + 7) == 1);
	CHECK(din_n == 1);

	uCtrl.link->clock(true, 96, 0);
	uCtrl.link->setParam(CV, CV16_OUT + 3, 12345);
	uCtrl.link->setParam(GATES, GATE16_ALL, 0x8001);
	uCtrl.link->service();
	CHECK(ulink_node_value(&cv.node, CV16_OUT + 3) == 0 && ulink_node_value(&gates.node, GATE16_ALL) == 0);
	digitalWrite(SYNC_PIN, HIGH);
	uCtrl.link->tick(0);
	digitalWrite(SYNC_PIN, LOW);
	CHECK(ulink_node_value(&cv.node, CV16_OUT + 3) == 12345 && ulink_node_value(&gates.node, GATE16_ALL) == 0x8001);

	printf("uCtrl brain: %d checks, %d failures\n", checks, failures);
	return failures != 0;
}

#else /* the same firmware tree as a module, a bare uLink host as the brain */

static TwoWire wm;

static int to_module(void *, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
	sim_a.now_us += 10 + (1 + wn + rn) * 9 * 25 / 10;
	int res = wm.targetXfer(addr, w, wn, r, rn);
	uCtrl.run();
	return res;
}
static uint32_t h_micros(void *) { return micros(); }
static void h_delay(void *, uint32_t ms) { run_ms((int)ms); }
static const ulink_host_hal_t hal = { to_module, h_micros, h_delay, nullptr };

static void onDin(uint8_t, uint16_t value) { uCtrl.link->setParam(LINK_BRAIN, STRIP_BUTTON + 4, value ? 1 : 0); }
static void onParam(uint8_t link, uint8_t param, uint16_t value)
{
	link_n++;
	link_id = link;
	link_param = param;
	link_value = value;
}
static uint8_t ev_id;
static uint16_t ev_value;
static void onEvent(void *, uint8_t, uint8_t id, uint16_t value, uint32_t) { ev_id = id; ev_value = value; din_n++; }

int main()
{
	static const uint8_t uid[12] = { 9, 8, 7, 6, 5, 4, 3, 2, 1, 0, 1, 2 };
	static ulink_host_node_t table[4];
	static ulink_host_t host;
	ulink_sim_bus_init(&sim_a);

	uCtrl.initDin();
	uCtrl.din->plug(BUTTON_PIN);
	uCtrl.din->setCallback(onDin);
	uCtrl.initLink();
	CHECK(uCtrl.link->beModule(&wm, MOD_PIN3, LINK_TRACK_STRIP));
	uCtrl.link->setUid(uid);
	uCtrl.link->setCallback(onParam);
	uCtrl.init();

	ulink_host_init(&host, &hal, nullptr, table, 4);
	ulink_host_on_event(&host, onEvent, nullptr);
	CHECK(ulink_host_enumerate(&host) == 1);
	CHECK(table[0].id.module_type == LINK_TRACK_STRIP.module_type && table[0].id.groups == 2);
	CHECK(memcmp(table[0].id.uid, uid, sizeof(uid)) == 0);

	uint16_t v = 200;
	CHECK(ulink_host_set(&host, 0, STRIP_LED + 1, &v, 1) == 0);
	run_ms(1);
	CHECK(link_n == 1 && link_id == LINK_BRAIN && link_param == STRIP_LED + 1 && link_value == 200);

	button_down = true;
	run_ms(50);
	ulink_host_service(&host);
	CHECK(din_n == 1 && ev_id == STRIP_BUTTON + 4 && ev_value == 1);

	printf("uCtrl module: %d checks, %d failures\n", checks, failures);
	return failures != 0;
}

#endif
#endif
