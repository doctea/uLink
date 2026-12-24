/*
 * uLink — Arduino Wire HALs.
 *
 * Host: any core with TwoWire (ESP32, Teensy, RP2040, STM32duino).
 * Node: Arduino cores with Wire target mode. Limits of this path, to be settled by
 *       the PY32 silicon test (phase 0): most Wire implementations do not accept the
 *       general call, so EVICT (moving off another chip's address) doesn't reach them, and
 *       they run onReceive/onRequest with their own buffering. The bare-metal port in
 *       hal/py32 is the reference node port.
 *
 * NOT YET VERIFIED ON HARDWARE.
 *
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_WIRE_HPP
#define ULINK_WIRE_HPP

#include <Arduino.h>
#include <Wire.h>
#include "../../cpp/ULink.hpp"

namespace ulink {

/* ---- host ---- */

struct WireBus {
	TwoWire *wire;
	int8_t irq_pin; /* -1: polled bus */

	static int xfer(void *ctx, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
	{
		TwoWire *wire = static_cast<WireBus *>(ctx)->wire;
		if (wn) {
			wire->beginTransmission(addr);
			if (wire->write(w, wn) != wn) {
				wire->endTransmission(true);
				return -1;
			}
			/* keep the bus (repeated START) when a read follows */
			if (wire->endTransmission(rn == 0) != 0)
				return -1;
		}
		if (rn) {
			/* (uint8_t, uint8_t) is the one overload every core has; rn <= ULINK_MAX_RESP */
			size_t got = wire->requestFrom((uint8_t)addr, (uint8_t)rn);
			if (got != rn) {
				while (wire->available())
					wire->read();
				return -1;
			}
			for (size_t i = 0; i < rn; i++)
				r[i] = (uint8_t)wire->read();
		}
		return 0;
	}
	static uint32_t micros_(void *) { return micros(); }
	static void delay_(void *, uint32_t ms) { delay(ms); }
	static bool irq(void *ctx)
	{
		int8_t pin = static_cast<WireBus *>(ctx)->irq_pin;
		return pin >= 0 && digitalRead(pin) == LOW;
	}
};

static const ulink_host_hal_t wire_host_hal = { WireBus::xfer, WireBus::micros_, WireBus::delay_, WireBus::irq };
static const ulink_host_hal_t wire_host_hal_polled = { WireBus::xfer, WireBus::micros_, WireBus::delay_, nullptr };

/*
 * Wire must already be configured (pins, clock, setTimeOut / finite timeout).
 * irq_pin: the bus IRQ line (pull-up on the brain board), -1 for a polled bus.
 * For a SYNC port use beginWireHostSync() and pulse the pin on every clock tick.
 */
inline void beginWireHost(Host &host, WireBus &bus, TwoWire &wire, int8_t irq_pin)
{
	bus.wire = &wire;
	bus.irq_pin = irq_pin;
	if (irq_pin >= 0)
		pinMode(irq_pin, INPUT);
	host.begin(irq_pin >= 0 ? &wire_host_hal : &wire_host_hal_polled, &bus);
}

/* pin 3 of this port is SYNC: an output, idle low, one rising edge per clock tick */
inline void beginWireHostSync(Host &host, WireBus &bus, TwoWire &wire, uint8_t sync_pin)
{
	digitalWrite(sync_pin, LOW);
	pinMode(sync_pin, OUTPUT);
	beginWireHost(host, bus, wire, -1);
	host.line(ULINK_LINE_SYNC);
}

/* ---- node (Wire target mode) ---- */

class WireNode {
public:
	/* one node per MCU. irq_pin: the pin on bus pin 3 (IRQ or SYNC, the brain decides),
	 * -1 when it isn't wired: outputs then apply on arrival, inputs need a polled port */
	static bool begin(Node &node, TwoWire &wire, int8_t irq_pin, const ulink_identity_t &id,
	                  const ulink_contract_t &contract, uint8_t persisted_addr = 0)
	{
		state().node = &node;
		state().wire = &wire;
		state().irq_pin = irq_pin;
		if (irq_pin >= 0) {
			digitalWrite(irq_pin, HIGH);
			pinMode(irq_pin, INPUT); /* released = high-Z (open drain emulation) */
		}
		if (!node.begin(&hal(), nullptr, id, contract, persisted_addr))
			return false;
		wire.onReceive(onReceive);
		wire.onRequest(onRequest);
		return true;
	}

private:
	static void setAddress(void *, uint8_t addr)
	{
		state().wire->end();
		state().wire->begin(addr);
		state().wire->onReceive(onReceive);
		state().wire->onRequest(onRequest);
	}
	static void irq(void *, bool on)
	{
		if (state().irq_pin < 0)
			return;
		if (on) {
			pinMode(state().irq_pin, OUTPUT);
			digitalWrite(state().irq_pin, LOW);
		} else {
			pinMode(state().irq_pin, INPUT);
		}
	}
	static void line(void *, uint8_t mode)
	{
		if (state().irq_pin < 0)
			return;
		if (mode == ULINK_LINE_SYNC)
			attachInterrupt(digitalPinToInterrupt(state().irq_pin), onSync, RISING);
		else
			detachInterrupt(digitalPinToInterrupt(state().irq_pin));
	}
	static void onSync() { state().node->sync(); }
	static uint32_t micros_(void *) { return micros(); }
	static void onReceive(int n)
	{
		uint8_t buf[ULINK_MAX_REQ];
		uint8_t len = 0;
		while (state().wire->available() && len < sizeof(buf))
			buf[len++] = (uint8_t)state().wire->read();
		while (state().wire->available())
			state().wire->read();
		(void)n;
		state().node->receive(false, buf, len);
	}
	static void onRequest()
	{
		const uint8_t *buf;
		uint8_t len = state().node->response(&buf);
		state().wire->write(buf, len);
	}

	/* C++11: header-only statics live in inline functions, not static inline members */
	struct State { Node *node; TwoWire *wire; int8_t irq_pin; };
	static State &state() { static State s = { nullptr, nullptr, -1 }; return s; }
	static const ulink_target_hal_t &hal()
	{
		static const ulink_target_hal_t wired = { setAddress, irq, micros_, nullptr, nullptr, line };
		/* without line() the node doesn't offer SYNC: no edge would ever apply a staged value */
		static const ulink_target_hal_t unwired = { setAddress, irq, micros_, nullptr, nullptr, nullptr };
		return state().irq_pin >= 0 ? wired : unwired;
	}
};

} // namespace ulink

#endif /* ULINK_WIRE_HPP */
