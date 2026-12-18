/* TwoWire on the uLink bus simulator.
 * Controller: endTransmission(false) holds the write part for the next
 * requestFrom(), like a repeated START.
 * Target: begin(addr) + onReceive/onRequest; a test drives it with targetXfer(). */
#ifndef WIRE_STUB_H
#define WIRE_STUB_H
#include "Arduino.h"
class TwoWire {
public:
	void begin() { target_ = false; }
	void begin(uint8_t addr) { target_ = true; taddr_ = addr; }
	void end() { target_ = false; }
	void onReceive(void (*f)(int)) { on_rx_ = f; }
	void onRequest(void (*f)()) { on_rq_ = f; }
	void beginTransmission(uint8_t addr) { addr_ = addr; wn_ = 0; }
	size_t write(const uint8_t *b, size_t n)
	{
		if (wn_ + n > sizeof(w_)) return 0;
		memcpy(w_ + wn_, b, n); wn_ += n; return n;
	}
	uint8_t endTransmission(bool stop = true)
	{
		if (!stop) { held_ = true; return 0; }
		held_ = false;
		return ulink_sim_xfer(stub_bus, addr_, w_, wn_, nullptr, 0) == 0 ? 0 : 2;
	}
	uint8_t requestFrom(uint8_t addr, uint8_t n)
	{
		size_t wn = held_ ? wn_ : 0;
		held_ = false; rn_ = 0; rp_ = 0;
		if (ulink_sim_xfer(stub_bus, addr, w_, wn, r_, n) != 0) return 0;
		rn_ = n; return n;
	}
	int available() { return (int)(rn_ - rp_); }
	int read() { return rp_ < rn_ ? r_[rp_++] : -1; }

	/* the bus side of target mode: what a controller does to this device */
	bool targeted(uint8_t addr) const { return target_ && addr == taddr_; }
	uint8_t targetAddress() const { return target_ ? taddr_ : 0; }
	int targetXfer(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
	{
		if (!targeted(addr)) return -1;
		if (wn) {
			memcpy(r_, w, wn); rn_ = wn; rp_ = 0;
			if (on_rx_) on_rx_((int)wn);
			rn_ = rp_ = 0;
		}
		if (rn) {
			wn_ = 0;
			if (on_rq_) on_rq_();
			for (size_t i = 0; i < rn; i++) r[i] = i < wn_ ? w_[i] : 0xFF;
			wn_ = 0;
		}
		return 0;
	}
private:
	uint8_t addr_ = 0, w_[128], r_[128];
	size_t wn_ = 0, rn_ = 0, rp_ = 0;
	bool held_ = false;
	bool target_ = false;
	uint8_t taddr_ = 0;
	void (*on_rx_)(int) = nullptr;
	void (*on_rq_)() = nullptr;
};
extern TwoWire Wire;
#endif
