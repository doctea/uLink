/*
 * uLink — thin C++ wrapper over the C99 core, used by uCtrl.
 * MIT License - (c) 2026 - Romulo Silva - contact@midilab.co
 */
#ifndef ULINK_HPP
#define ULINK_HPP

#include "../src/ulink_host.h"
#include "../src/ulink_node.h"

namespace ulink {

class Host {
public:
	Host(ulink_host_node_t *table, uint8_t size) : table_(table), size_(size) {}

	void begin(const ulink_host_hal_t *hal, void *ctx) { ulink_host_init(&h_, hal, ctx, table_, size_); }
	void onEvent(ulink_event_cb_t cb, void *user = nullptr) { ulink_host_on_event(&h_, cb, user); }

	int enumerate() { return ulink_host_enumerate(&h_); }
	int service() { return ulink_host_service(&h_); }

	int set(uint8_t node, uint8_t id, uint16_t v) { return ulink_host_set(&h_, node, id, &v, 1); }
	int set(uint8_t node, uint8_t id, const uint16_t *v, uint8_t n) { return ulink_host_set(&h_, node, id, v, n); }
	int setChecked(uint8_t node, uint8_t id, const uint16_t *v, uint8_t n) { return ulink_host_set_checked(&h_, node, id, v, n); }
	int get(uint8_t node, uint8_t id, uint16_t *v, uint8_t n = 1) { return ulink_host_get(&h_, node, id, v, n); }
	int desc(uint8_t node, uint8_t group, ulink_desc_t *d) { return ulink_host_desc(&h_, node, group, d); }
	int notify(uint8_t node, uint8_t id, uint8_t n, bool on) { return ulink_host_notify(&h_, node, id, n, on); }
	int latch(uint8_t group = 0xFF) { return ulink_host_latch(&h_, group); }
	int transport(uint8_t state) { return ulink_host_transport(&h_, state); }
	int flash(uint8_t node, const uint8_t *header, ulink_image_read_t read, void *src,
	          ulink_progress_cb_t progress = nullptr, void *user = nullptr)
	{
		return ulink_host_flash(&h_, node, header, read, src, progress, user);
	}

	uint8_t size() const { return size_; }
	const ulink_host_node_t &node(uint8_t i) const { return table_[i]; }
	/* first present node of a module type, -1 if none */
	int find(uint16_t module_type, uint8_t nth = 0) const
	{
		for (uint8_t i = 0; i < size_; i++)
			if (table_[i].present && table_[i].id.module_type == module_type && nth-- == 0)
				return i;
		return -1;
	}
	ulink_host_t *raw() { return &h_; }

private:
	ulink_host_t h_;
	ulink_host_node_t *table_;
	uint8_t size_;
};

template <uint8_t N>
class HostN : public Host {
public:
	HostN() : Host(table_, N) {}
private:
	ulink_host_node_t table_[N];
};

class Node {
public:
	bool begin(const ulink_target_hal_t *hal, void *ctx, const ulink_identity_t &id,
	           const ulink_desc_t *groups, uint8_t ngroups, uint8_t persisted_addr = 0)
	{
		return ulink_node_init(&n_, hal, ctx, &id, groups, ngroups, persisted_addr);
	}
	void callbacks(ulink_write_cb_t w, ulink_sync_cb_t s = nullptr, void *user = nullptr) { ulink_node_set_callbacks(&n_, w, s, user); }

	void receive(bool gc, const uint8_t *buf, uint8_t len) { ulink_node_on_receive(&n_, gc, buf, len); }
	uint8_t response(const uint8_t **buf) { return ulink_node_response(&n_, buf); }
	void poll() { ulink_node_poll(&n_); }

	void post(uint8_t id, uint16_t v) { ulink_node_post(&n_, id, v); }
	void postAt(uint8_t id, uint16_t v, uint32_t t_us) { ulink_node_post_at(&n_, id, v, t_us); }
	uint16_t value(uint8_t id) const { return ulink_node_value(&n_, id); }
	bool takeDirty(uint8_t *id) { return ulink_node_take_dirty(&n_, id); }
	uint8_t address() const { return n_.t.addr; }
	ulink_node_t *raw() { return &n_; }

private:
	ulink_node_t n_;
};

} // namespace ulink

#endif /* ULINK_HPP */
