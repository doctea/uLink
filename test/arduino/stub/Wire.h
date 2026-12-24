/* TwoWire on the uLink bus simulator.
 * Controller: endTransmission(false) holds the write part for the next
 * requestFrom(), like a repeated START.
 * Target: begin(addr) + onReceive/onRequest; a test drives it with targetXfer().
 * A second bus gets its own simulator, on the time base of stub_bus.
 * connect(): wire a controller straight to a TwoWire in target mode instead. loop: the
 * other board goes on running, here after every transfer. */
#ifndef WIRE_STUB_H
#define WIRE_STUB_H
#include "Arduino.h"
class TwoWire {
public:
	TwoWire(ulink_sim_bus_t *bus = nullptr) : bus_(bus) {}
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
		return xfer(addr_, wn_, nullptr, 0) == 0 ? 0 : 2;
	}
	uint8_t requestFrom(uint8_t addr, uint8_t n)
	{
		size_t wn = held_ ? wn_ : 0;
		held_ = false; rn_ = 0; rp_ = 0;
		if (xfer(addr, wn, r_, n) != 0) return 0;
		rn_ = n; return n;
	}
	int available() { return (int)(rn_ - rp_); }
	int read() { return rp_ < rn_ ? r_[rp_++] : -1; }

	void connect(TwoWire *target, void (*loop)()) { peer_ = target; peer_loop_ = loop; }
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
	/* command byte and address of the last transfers, oldest first */
	uint8_t log_cmd[64], log_addr[64];
	int log_n = 0;
private:
	int xfer(uint8_t addr, size_t wn, uint8_t *r, size_t rn)
	{
		ulink_sim_bus_t *b = bus_ ? bus_ : stub_bus;
		if (b->now_us < stub_bus->now_us) b->now_us = stub_bus->now_us;
		if (log_n < 64) { log_cmd[log_n] = wn ? w_[0] : 0; log_addr[log_n++] = addr; }
		int res;
		if (peer_) {
			b->now_us += 10 + (1 + wn + rn) * 9 * 25 / 10;
			res = peer_->targetXfer(addr, w_, wn, r, rn);
			peer_loop_();
		} else {
			res = ulink_sim_xfer(b, addr, w_, wn, r, rn);
		}
		if (stub_bus->now_us < b->now_us) stub_bus->now_us = b->now_us;
		return res;
	}
	ulink_sim_bus_t *bus_;
	TwoWire *peer_ = nullptr;
	void (*peer_loop_)() = nullptr;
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
