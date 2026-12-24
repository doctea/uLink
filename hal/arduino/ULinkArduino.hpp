/*
 * uLink — ulink::Link: modules as parameters, for any Arduino core. The same calls on both ends.
 *
 * Brain:
 *     #include "uLink/hal/arduino/ULinkArduino.hpp"
 *     #include "uLink/modules/cv16.h"
 *     #include "uLink/modules/track_strip.h"
 *
 *     ulink::Link uLink;
 *     enum { CV, STRIP };                         // link ids: the order of the plug() calls
 *
 *     void onParam(uint8_t id, uint8_t param, uint16_t value) {
 *         if (id == STRIP && param < STRIP_BUTTON + STRIP_COUNT)
 *             uLink.setParam(STRIP, STRIP_LED + param - STRIP_BUTTON, value ? 255 : 0);
 *     }
 *     void setup() {
 *         Wire.begin(); Wire.setClock(400000);    // and a finite timeout
 *         Wire1.begin(); Wire1.setClock(400000);
 *         uLink.addBus(&Wire, SYNC_PIN, LINK_SYNC);
 *         uLink.addBus(&Wire1, IRQ_PIN, LINK_IRQ);
 *         uLink.plug(LINK_CV16);
 *         uLink.plug(LINK_TRACK_STRIP);
 *         uLink.setCallback(onParam);
 *         uLink.init();
 *     }
 *     void loop() { uLink.run(); }                 // uLink.setParam(CV, CV16_OUT + 3, pitch) anywhere
 *
 * Module: the only link is the brain.
 *         uLink.beModule(&Wire, PIN3, LINK_TRACK_STRIP);
 *         uLink.setCallback(onParam);              // the brain set a parameter
 *         uLink.init();
 *         uLink.setParam(LINK_BRAIN, STRIP_BUTTON + n, pressed);
 *
 * setParam() and getParam() never touch the bus: fine in a clock callback. On ESP32 every bus has
 * its own task. On other cores run() does the transfers, so call it often.
 *
 * NOT YET VERIFIED ON HARDWARE.
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_ARDUINO_HPP
#define ULINK_ARDUINO_HPP

#include "ULinkWire.hpp"
#include "../../src/ulink_brain.h"

#if (defined(ARDUINO_ARCH_ESP32) || defined(ESP32)) && !defined(ULINK_NO_TASKS)
#define ULINK_TASKS
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#endif
#if defined(ARDUINO_ARCH_RP2040)
#include <pico/unique_id.h>
#endif

#ifndef ULINK_BUS_MODULES
#define ULINK_BUS_MODULES 16 /* modules per bus */
#endif

/* what bus pin 3 is on a port */
enum { LINK_POLLED = ULINK_LINE_OFF, LINK_IRQ = ULINK_LINE_IRQ, LINK_SYNC = ULINK_LINE_SYNC };

/* on a module: the link id of the brain */
enum { LINK_BRAIN = 0 };

namespace ulink {

class Link {
public:
	/* ---- brain: before init() ---- */

	/* the bus is set up (pins, clock, timeout). pin: bus pin 3. Returns the bus index, < 0 on error */
	int8_t addBus(TwoWire *wire, int8_t pin = -1, uint8_t role = LINK_IRQ)
	{
		if (wire == nullptr || node_ != nullptr || started_ || (brain_ != nullptr && brain_->core.buses >= ULINK_BRAIN_MAX_BUSES))
			return -1;
		needBrain();
		Bus *bus = new Bus(); /* allocated once, for ever */
		if (pin >= 0 && role == LINK_SYNC)
			beginWireHostSync(bus->host, bus->wire, *wire, (uint8_t)pin);
		else
			beginWireHost(bus->host, bus->wire, *wire, role == LINK_IRQ ? pin : -1);
		bus->host.raw()->poll_us = pollPeriodMs * 1000UL;
		int8_t i = (int8_t)ulink_brain_add_bus(&brain_->core, bus->host.raw());
		brain_->bus[i] = bus;
		bus->link = this;
		bus->index = (uint8_t)i;
		return i;
	}

	/* addresses of other chips on this bus, never touched. Up to 16, kept by pointer */
	void skip(uint8_t bus, const uint8_t *addrs, uint8_t n)
	{
		if (brain_ != nullptr && bus < brain_->core.buses)
			brain_->bus[bus]->host.skip(addrs, n);
	}

	/* expect a module, on whichever bus it is. Returns its link id: 0, 1, 2... in the order of the
	 * calls, whatever is really plugged in. Plug CV modules before gate modules: clocked values are
	 * sent in this order */
	int8_t plug(const ulink_contract_t &module)
	{
		if (node_ != nullptr || started_ || (brain_ != nullptr && brain_->core.links >= ULINK_BRAIN_MAX_LINKS))
			return -1;
		needBrain();
		return (int8_t)ulink_brain_plug(&brain_->core, new ulink_link_t, &module);
	}

	/* ---- module: before init() ---- */

	/* pin3: the pin on bus pin 3, IRQ or SYNC as the brain decides. -1 when it isn't wired */
	bool beModule(TwoWire *wire, int8_t pin3, const ulink_contract_t &module, uint8_t hw_rev = 1,
	              uint8_t fw_major = 0, uint8_t fw_minor = 1, uint8_t fw_patch = 0)
	{
		if (wire == nullptr || brain_ != nullptr || node_ != nullptr)
			return false;
		node_ = new Module();
		memset(&node_->id, 0, sizeof(node_->id));
		node_->wire = wire;
		node_->pin = pin3;
		node_->contract = &module;
		node_->id.hw_rev = hw_rev;
		node_->id.fw_major = fw_major;
		node_->id.fw_minor = fw_minor;
		node_->id.fw_patch = fw_patch;
		chipUid(node_->id.uid);
		return true;
	}

	/* 12 bytes, different on every board. Only for chips without a unique id of their own */
	void setUid(const uint8_t *uid)
	{
		if (node_ != nullptr)
			memcpy(node_->id.uid, uid, ULINK_UID_LEN);
	}

	/* exact outputs on a SYNC port. Both run in the interrupt: keep them short.
	 * load: a value for the next edge arrived, prepare the hardware with it (DAC buffer, shift register)
	 * fire: the edge of this tick, only pulse LDAC or RCLK
	 * The callback of setCallback() then gets the values that don't wait: load and fire them */
	void setLoadCallback(void (*load)(uint8_t param, uint16_t value)) { load_ = load; }
	void setFireCallback(void (*fire)(uint32_t tick)) { fire_ = fire; }

	/* the outputs are disabled, e.g. no rack power: the brain sees ULINK_LINK_OUTPUTS_OFF */
	void setOutputsOff(bool off)
	{
		if (node_ != nullptr)
			node_->node.outputsOff(off);
	}

	/* ---- both ---- */

	/* brain: finds the modules (up to ~0.5 s per bus) and starts the bus tasks.
	 * module: answers on the bus from here on */
	bool init()
	{
		if (started_)
			return false;
		if (node_ != nullptr) {
			if (!WireNode::begin(node_->node, *node_->wire, node_->pin, node_->id, *node_->contract))
				return false;
			node_->node.callbacks(nullptr, onFire, this);
			if (load_ != nullptr)
				node_->node.onStage(onLoad);
			return started_ = true;
		}
		if (brain_ == nullptr)
			return false;
		ulink_brain_scan(&brain_->core);
		started_ = true;
		startTasks();
		return true;
	}

	/* from loop(): runs the callback */
	void run()
	{
		if (!started_)
			return;
		if (node_ != nullptr) {
			runModule();
			return;
		}
#if !defined(ULINK_TASKS)
		service();
#endif
		for (uint8_t n = ULINK_BRAIN_QUEUE; n && ulink_brain_poll(&brain_->core); n--) {}
	}

	/* false: this module has no such parameter to set, or the value is out of range.
	 * brain: also fine for a missing module, it gets the value when it appears. While the clock
	 * runs, clocked parameters wait for the next edge: set at tick N what plays at tick N + 1.
	 * module: tells the brain */
	bool setParam(uint8_t link, uint8_t param, uint16_t value)
	{
		if (brain_ != nullptr)
			return ulink_brain_set(&brain_->core, link, param, value);
		if (node_ == nullptr || link != LINK_BRAIN)
			return false;
		const ulink_desc_t *d = ulink_desc_find(node_->contract->params, node_->contract->nparams, param);
		if (d == nullptr || !started_ || !ulink_desc_in_range(d, value))
			return false;
		node_->node.post(param, value);
		return true;
	}

	/* the last value known. 0 if there is none */
	uint16_t getParam(uint8_t link, uint8_t param)
	{
		if (brain_ != nullptr)
			return ulink_brain_get(&brain_->core, link, param);
		return node_ != nullptr && link == LINK_BRAIN && started_ ? node_->node.value(param) : 0;
	}

	/* the other end changed a parameter. Runs from run() */
	void setCallback(void (*callback)(uint8_t link, uint8_t param, uint16_t value)) { callback_ = callback; }

	/* ULINK_LINK_READY, _MISSING, _OUTPUTS_OFF (works, but e.g. no rack power),
	 * _MISMATCH (its firmware needs an update) */
	uint8_t state(uint8_t link) const
	{
		if (brain_ != nullptr)
			return ulink_brain_state(&brain_->core, link);
		return node_ != nullptr && started_ && node_->node.found() ? ULINK_LINK_READY : ULINK_LINK_MISSING;
	}

	/* ---- brain: the clock of the SYNC ports ----
	 * start: clock(true), set what plays at tick 0, service(), then start the clock
	 * tick:  raise SYNC first thing, tick(n), set what plays at n + 1, lower SYNC
	 * stop:  stop the clock, then clock(false): from here on everything plays at once again */
	void clock(bool running, uint16_t ppqn = 96, uint32_t next_tick = 0)
	{
		if (brain_ != nullptr)
			ulink_brain_clock(&brain_->core, running, ppqn, next_tick);
	}
	void tick(uint32_t tick)
	{
		if (brain_ != nullptr)
			ulink_brain_tick(&brain_->core, tick);
	}

	/* brain: do the waiting transfers now. When it returns, what was set before has been sent.
	 * Not from an interrupt or a clock callback */
	void service()
	{
		if (brain_ == nullptr || !started_)
			return;
		for (uint8_t i = 0; i < brain_->core.buses; i++)
			service(i);
	}

	/* brain: look for modules plugged in after init(). Takes the buses for up to ~0.5 s each.
	 * Returns the number of modules found, < 0 on error */
	int scan()
	{
		if (brain_ == nullptr || !started_)
			return -1;
		for (uint8_t i = 0; i < brain_->core.buses; i++)
			lock(i, true);
		int r = ulink_brain_scan(&brain_->core);
		for (uint8_t i = 0; i < brain_->core.buses; i++)
			unlock(i);
		return r;
	}

	/* brain: new firmware for a module, see ulink_brain_flash(). Takes seconds */
	int flash(uint8_t link, const uint8_t *header, ulink_image_read_t read, void *src,
	          ulink_progress_cb_t progress = nullptr, void *user = nullptr)
	{
		if (brain_ == nullptr || !started_ || link >= brain_->core.links)
			return ULINK_E_ARG;
		uint8_t bus = brain_->core.link[link]->bus;
		lock(bus, true);
		int r = ulink_brain_flash(&brain_->core, link, header, read, src, progress, user);
		unlock(bus);
		return r;
	}

	/* brain: micros() when the change happened whose callback is running */
	uint32_t eventTime() const { return brain_ != nullptr ? brain_->core.event_time : 0; }
	uint16_t errors() const { return brain_ != nullptr ? brain_->core.errors : 0; } /* writes without an answer */
	uint16_t drops() const { return brain_ != nullptr ? brain_->core.drops : 0; }   /* run() was called too rarely */

	/* before addBus() */
	uint8_t pollPeriodMs = 2; /* how often inputs are read on a port without IRQ */
	/* before init(), ESP32 */
	uint8_t taskPriority = 10; /* of a SYNC port. The others run at half of it */
	uint8_t taskCore = 0;

private:
	struct Bus {
		HostN<ULINK_BUS_MODULES> host;
		WireBus wire;
		Link *link;
		uint8_t index;
#if defined(ULINK_TASKS)
		TaskHandle_t task = nullptr;
		SemaphoreHandle_t mutex = nullptr;
#endif
	};
	struct Brain {
		ulink_brain_t core;
		Bus *bus[ULINK_BRAIN_MAX_BUSES];
#if defined(ULINK_TASKS)
		portMUX_TYPE mux;
#endif
	};
	struct Module {
		Node node;
		TwoWire *wire;
		int8_t pin;
		const ulink_contract_t *contract;
		ulink_identity_t id;
	};

	Brain *brain_ = nullptr;
	Module *node_ = nullptr;
	bool started_ = false;
	void (*callback_)(uint8_t, uint8_t, uint16_t) = nullptr;
	void (*load_)(uint8_t, uint16_t) = nullptr;
	void (*fire_)(uint32_t) = nullptr;

	void needBrain()
	{
		if (brain_ != nullptr)
			return;
		static const ulink_brain_port_t port = { enter, leave, wake };
		brain_ = new Brain();
#if defined(ULINK_TASKS)
		portMUX_INITIALIZE(&brain_->mux);
#endif
		ulink_brain_init(&brain_->core, &port, this);
		ulink_brain_on_param(&brain_->core, onChange, this);
	}

	static void onChange(void *self, uint8_t link, uint8_t param, uint16_t value)
	{
		Link *l = static_cast<Link *>(self);
		if (l->callback_ != nullptr)
			l->callback_(link, param, value);
	}

	/* ---- module ---- */

	static void onLoad(void *self, uint8_t param, uint16_t value) { static_cast<Link *>(self)->load_(param, value); }
	static void onFire(void *self, uint32_t tick)
	{
		Link *l = static_cast<Link *>(self);
		if (l->fire_ != nullptr)
			l->fire_(tick);
	}

	void runModule()
	{
		node_->node.poll();
		for (;;) {
			uint8_t id;
			/* the I2C and SYNC interrupts set bits of the same bytes */
			noInterrupts();
			bool got = node_->node.takeDirty(&id);
			interrupts();
			if (!got)
				return;
			if (callback_ != nullptr)
				callback_(LINK_BRAIN, id, node_->node.value(id));
		}
	}

	static void chipUid(uint8_t *uid)
	{
#if defined(UID_BASE) /* STM32, PY32 */
		const volatile uint8_t *p = (const volatile uint8_t *)UID_BASE;
		for (uint8_t i = 0; i < ULINK_UID_LEN; i++)
			uid[i] = p[i];
#elif defined(ARDUINO_ARCH_RP2040)
		pico_unique_board_id_t id;
		pico_get_unique_board_id(&id);
		memcpy(uid, id.id, PICO_UNIQUE_BOARD_ID_SIZE_BYTES < ULINK_UID_LEN ? PICO_UNIQUE_BOARD_ID_SIZE_BYTES : ULINK_UID_LEN);
#elif defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
		uint64_t mac = ESP.getEfuseMac();
		for (uint8_t i = 0; i < 8; i++)
			uid[i] = (uint8_t)(mac >> (i * 8));
#else
		(void)uid;
#endif
	}

	/* ---- brain ---- */

	void service(uint8_t i)
	{
		if (!lock(i, false))
			return;
		ulink_brain_service(&brain_->core, i);
		unlock(i);
	}

#if defined(ULINK_TASKS)
	static uint32_t enter(void *self) { portENTER_CRITICAL_SAFE(&static_cast<Link *>(self)->brain_->mux); return 0; }
	static void leave(void *self, uint32_t) { portEXIT_CRITICAL_SAFE(&static_cast<Link *>(self)->brain_->mux); }
	static void wake(void *self, uint8_t i) { notify(static_cast<Link *>(self)->brain_->bus[i]); }

	static void notify(Bus *bus)
	{
		if (bus->task == nullptr)
			return;
		if (!xPortInIsrContext()) {
			xTaskNotifyGive(bus->task);
			return;
		}
		BaseType_t woken = pdFALSE;
		vTaskNotifyGiveFromISR(bus->task, &woken);
		if (woken)
			portYIELD_FROM_ISR();
	}
	static void onIrq(void *bus) { notify(static_cast<Bus *>(bus)); }

	static void task(void *arg)
	{
		Bus *bus = static_cast<Bus *>(arg);
		TickType_t period = pdMS_TO_TICKS(1) > 0 ? pdMS_TO_TICKS(1) : 1;
		for (;;) {
			/* something was set, the IRQ line fell, or 1 ms: IRQ is a level, a missed edge is no loss */
			ulTaskNotifyTake(pdTRUE, period);
			bus->link->service(bus->index);
		}
	}

	void startTasks()
	{
		for (uint8_t i = 0; i < brain_->core.buses; i++) {
			Bus *bus = brain_->bus[i];
			uint8_t prio = bus->host.raw()->line == ULINK_LINE_SYNC ? taskPriority : (uint8_t)(taskPriority / 2);
			bus->mutex = xSemaphoreCreateMutex();
			xTaskCreatePinnedToCore(task, "uLink", 4096, bus, prio ? prio : 1, &bus->task, taskCore);
			if (bus->wire.irq_pin >= 0)
				attachInterruptArg(digitalPinToInterrupt(bus->wire.irq_pin), onIrq, bus, FALLING);
		}
	}
	bool lock(uint8_t i, bool wait)
	{
		SemaphoreHandle_t m = brain_->bus[i]->mutex;
		return m == nullptr || xSemaphoreTake(m, wait ? portMAX_DELAY : pdMS_TO_TICKS(50)) == pdTRUE;
	}
	void unlock(uint8_t i)
	{
		if (brain_->bus[i]->mutex != nullptr)
			xSemaphoreGive(brain_->bus[i]->mutex);
	}
#else
	/* restores the state it found, so it is safe in interrupts too */
	static uint32_t enter(void *)
	{
#if defined(__arm__)
		uint32_t s;
		__asm__ volatile("mrs %0, primask\n cpsid i" : "=r"(s) : : "memory");
		return s;
#elif defined(__AVR__)
		uint8_t s = SREG;
		cli();
		return s;
#else
		noInterrupts();
		return 0;
#endif
	}
	static void leave(void *, uint32_t s)
	{
#if defined(__arm__)
		__asm__ volatile("msr primask, %0" : : "r"(s) : "memory");
#elif defined(__AVR__)
		SREG = (uint8_t)s;
#else
		(void)s;
		interrupts();
#endif
	}
	static void wake(void *, uint8_t) {} /* run() gets to it */
	void startTasks() {}
	bool lock(uint8_t, bool) { return true; }
	void unlock(uint8_t) {}
#endif
};

} // namespace ulink

#endif /* ULINK_ARDUINO_HPP */
