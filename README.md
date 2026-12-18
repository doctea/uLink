# uLink

The brain ↔ expander protocol of [uMODULAR](https://github.com/midilab/uMODULAR) v2.
Any brain can drive any uMODULAR module over I²C. Modules describe their own
parameters, report timestamped events over a shared IRQ line, and can be
reflashed in the field over the same two wires.

- **[PROTOCOL.md](PROTOCOL.md)** — the spec. This is the contract; the code is the reference implementation.
- **[MODULES.md](MODULES.md)** — `vendor` / `module_type` registry.

## Layout

| Path | What |
|---|---|
| `src/ulink.h` | frame layout, command ids, codecs, CRCs (shared) |
| `src/ulink_host.*` | brain: enumeration, params, events, SYNC, firmware update |
| `src/ulink_node.*` | expander app: parameter table, event queue, IRQ |
| `src/ulink_boot.*` | expander bootloader core (flash over a HAL) |
| `src/ulink_target.*` | framing + SYS/ADDR shared by node and bootloader |
| `cpp/ULink.hpp` | C++ wrapper (used by uCtrl), C++11 |
| `hal/arduino/ULinkWire.hpp` | Arduino `TwoWire` host + target HAL (untested on hardware, C++11) |
| `hal/posix_sim/` | simulated bus for tests (wired-AND collisions, NOR flash, reboots, stalls) |
| `tools/ulf.py` | pack / inspect `.ulf` firmware files |

The core is C99 with no allocation and no platform dependency. A port provides
one `xfer()` function on the host, and `set_address`/`irq`/`micros` (plus
flash ops for the bootloader) on a node.

## How it works

A **brain** (the host: your instrument's main MCU) talks to **modules** (nodes:
a small MCU on each board) over I²C, plus one shared open-drain IRQ line.

- **Parameters.** A module publishes up to 64 parameters (ids `0..63`, 16-bit
  values) in typed groups: `button` 0..23, `led` 32..55... The brain reads the
  table (`PARAM_DESC`), then `set`s and `get`s values. Parameters flagged
  `NOTIFY` send **events** when they change.
- **Events.** A module queues each change with a timestamp and holds IRQ low
  until the brain has read them all. The brain reads only when IRQ is low, so
  an idle bus costs nothing.
- **Addresses.** None to configure. On `enumerate()` the brain finds every
  module, separates modules that picked the same temporary address, and gives
  each one a fixed address keyed by its chip's unique id.
- **Sync.** `latch()` applies staged `LATCHED` values (CV, gates) on every
  module at the same instant. `transport()` broadcasts start/stop.
- **Updates.** A module with the uLink bootloader can be reflashed by the brain
  from a `.ulf` file (SD card, UART, network...).

| Role | Include | Port it to a new platform with |
|---|---|---|
| brain | `src/ulink_host.h` (C) or `cpp/ULink.hpp` | one `xfer()`: write, then repeated START + read |
| module | `src/ulink_node.h` (C) or `cpp/ULink.hpp` | `set_address`, `irq`, `micros` + calls from your I²C target interrupt |
| either, on Arduino | `hal/arduino/ULinkWire.hpp` | nothing: `TwoWire` is the port |

Compile `src/*.c` with your firmware (C99, no allocation, no dependencies).

## Examples

Four ways to use it: brain or module, with [uCtrl](https://github.com/midilab/uCtrl)
or without. Mix them freely: a uCtrl brain drives a bare-metal module and a
Raspberry Pi drives a uCtrl module, because they all speak the same protocol.

| | Brain | Module |
|---|---|---|
| with uCtrl | [uCtrl brain](#brain-with-uctrl) | [uCtrl module](#module-with-uctrl) |
| Arduino, no uCtrl | [Arduino brain](#brain-on-arduino) | [Arduino module](#module-on-arduino) |
| no Arduino | [Linux brain + firmware update](#brain-on-linux-raspberry-pi) | [any MCU module](#module-on-any-mcu) |

The Arduino examples expect this repo in the sketch's `src/` folder
(`git submodule add https://github.com/midilab/uLink.git src/uLink`).

### Brain with uCtrl

uCtrl ships uLink in `module/link/uLink`. Remote module ports become ordinary
`din`/`dout`/`ain` ports, so the app code is the same as for local buttons and
leds. Build with `USE_LINK_MODULE` defined. Full guide: uCtrl README, section *Link*.

```cpp
#include <Arduino.h>
#include <Wire.h>
#include "src/uCtrl/uCtrl.h"

void onButton(uint8_t port, uint16_t value)
{
  uCtrl.dout->write(port, value);                  // led under the button
}

void setup()
{
  Wire.begin(8, 9, 400000);
  Wire.setTimeOut(10);
  uCtrl.initLink(&Wire, 10);                       // bus with its IRQ pin

  uCtrl.initDin();
  uCtrl.din->plugLink(LINK_TRACK_STRIP, 24);       // params 0..23 -> din ports 0..23
  uCtrl.din->setCallback(onButton);
  uCtrl.initDout();
  uCtrl.dout->plugLink(LINK_TRACK_STRIP, 24, 32);  // dout ports 0..23 -> params 32..55

  uCtrl.init();                                    // finds the modules
}

void loop()
{
  uCtrl.run();
}
```

### Module with uCtrl

The module firmware is an ordinary uCtrl sketch with the usual drivers.
`exportDin/Dout/Ain()` publish its ports as parameters. Build with
`USE_LINK_MODULE` and only the modules it uses (`-DUCTRL_CUSTOM_MODULES
-DUSE_DIN_MODULE -DUSE_DOUT_MODULE -DUSE_LINK_MODULE`).

```cpp
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include "src/uCtrl/uCtrl.h"

void setup()
{
  uCtrl.initLinkNode(&Wire, 5, LINK_TRACK_STRIP);  // IRQ pin, what this module is

  uCtrl.initDin(&SPI, 6);
  uCtrl.din->plugSR(3);                            // 24 buttons (74HC165)
  uCtrl.initDout(&SPI, 7);
  uCtrl.dout->plugSR(3);                           // 24 leds (74HC595)

  uCtrl.link->exportDin(0);                        // buttons -> params 0..23
  uCtrl.link->exportDout(32);                      // params 32..55 -> leds
  // your own: uCtrl.link->param(40, 1, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 1000, "rate");

  uCtrl.init();                                    // starts answering the brain
}

void loop()
{
  uCtrl.run();
}
```

### Brain on Arduino

Any core with `TwoWire` (ESP32, RP2040, Teensy, STM32duino). The callback gets
every event of every module; `set`/`get` address a module by its node index.

```cpp
#include <Arduino.h>
#include <Wire.h>
#include "src/uLink/hal/arduino/ULinkWire.hpp"

#define I2C_SDA  8
#define I2C_SCL  9
#define I2C_IRQ  10                       // shared open-drain IRQ line, pull-up on the brain

ulink::HostN<8> bus;                      // up to 8 modules on this bus
ulink::WireBus wire;

enum { BUTTON = 0, LED = 32 };            // track_strip parameter ids (MODULES.md)
int strip = -1;                           // node index of the first track_strip

// every notifying parameter that changed on any module, in order
void onEvent(void *, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us)
{
  if (node == strip && id < 24) {
    // button id pressed (1) or released (0); t_us is micros() of the edge
    bus.set(node, LED + id, value ? 255 : 0);   // light the led under it
  }
}

void setup()
{
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  Wire.setTimeOut(10);                    // never block forever on a stuck bus
  ulink::beginWireHost(bus, wire, Wire, I2C_IRQ);
  bus.onEvent(onEvent);

  bus.enumerate();                        // finds modules, assigns addresses
  strip = bus.find(0x0010);               // module_type track_strip (vendor in node(i).id.vendor)
}

void loop()
{
  bus.service();                          // reads events only while IRQ is low: cheap when idle
}
```

`HostN<N>` sizes the module table. For a second bus, use a second
`HostN`/`WireBus` pair on `Wire1`; pass `-1` as IRQ pin for a polled bus.

### Module on Arduino

Any core whose `Wire` supports target mode (`Wire.begin(address)` +
`onReceive`/`onRequest`): RP2040, STM32duino, AVR... Most of these don't receive
the I²C general call, so `LATCHED` parameters and `transport()` don't reach
them; use plain parameters there.

```cpp
#include <Arduino.h>
#include <Wire.h>
#include "src/uLink/hal/arduino/ULinkWire.hpp"

#define IRQ_PIN  5                        // drives the bus IRQ line low (open drain)
const uint8_t BUTTON_PINS[4] = { 2, 3, 4, 6 };
const uint8_t LED_PINS[4]    = { 7, 8, 9, 10 };

// what the brain sees: 4 buttons that notify, 4 writable leds
const ulink_desc_t PARAMS[] = {
  // first_id, count, type, flags, min, max, name
  { 0,  4, ULINK_T_BOOL, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1, "button" },
  { 32, 4, ULINK_T_BOOL, ULINK_P_R | ULINK_P_W, 0, 1, "led" },
};

ulink::Node node;
uint8_t last[4];

void setup()
{
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(BUTTON_PINS[i], INPUT_PULLUP);
    pinMode(LED_PINS[i], OUTPUT);
  }

  ulink_identity_t id = {};
  id.vendor = 0x8000;                     // 0x8000..0xFFFE: free for DIY, no registration
  id.module_type = 0x0001;
  id.hw_rev = 1;
  id.fw_major = 1;
  // id.uid: 12 bytes unique per board (chip UID, MAC...): two boards with the
  // same uid can't be told apart on the bus
  memcpy(id.uid, "my-board-001", 12);

  // starts the Wire target on a temporary address; don't call Wire.begin(addr)
  ulink::WireNode::begin(node, Wire, IRQ_PIN, id, PARAMS, 2);
}

void loop()
{
  node.poll();                            // address changes and resets requested by the brain

  // inputs: post a change, the node queues it and pulls IRQ low
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t pressed = digitalRead(BUTTON_PINS[i]) == LOW;
    if (pressed != last[i]) {
      last[i] = pressed;
      node.post(0 + i, pressed);
    }
  }

  // outputs: parameters the brain wrote since the last loop
  uint8_t pid;
  for (;;) {
    noInterrupts();                       // the I2C interrupt sets these too
    bool got = node.takeDirty(&pid);
    interrupts();
    if (!got) break;
    if (pid >= 32 && pid < 36)
      digitalWrite(LED_PINS[pid - 32], node.value(pid));
  }
}
```

### Brain on Linux (Raspberry Pi)

No Arduino: the whole port is `xfer()` on `/dev/i2c-N`. This one also updates
a module's firmware: `./brain flash 0 module.ulf`.

```c
/* cc -std=c99 -IuLink/src brain_linux.c uLink/src/ulink_common.c uLink/src/ulink_host.c -o brain */
#define _POSIX_C_SOURCE 200809L
#include <fcntl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "ulink_host.h"

/* one xfer = write, then repeated START + read: a single I2C_RDWR */
static int xfer(void *ctx, uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
	int fd = *(int *)ctx;
	struct i2c_msg msg[2];
	int n = 0;
	if (wn) msg[n++] = (struct i2c_msg){ .addr = addr, .flags = 0, .len = (__u16)wn, .buf = (__u8 *)w };
	if (rn) msg[n++] = (struct i2c_msg){ .addr = addr, .flags = I2C_M_RD, .len = (__u16)rn, .buf = r };
	struct i2c_rdwr_ioctl_data d = { msg, (__u32)n };
	return n && ioctl(fd, I2C_RDWR, &d) == n ? 0 : -1;
}
static uint32_t micros_(void *ctx)
{
	(void)ctx;
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint32_t)(t.tv_sec * 1000000u + t.tv_nsec / 1000);
}
static void delay_ms(void *ctx, uint32_t ms)
{
	(void)ctx;
	struct timespec t = { ms / 1000, (long)(ms % 1000) * 1000000L };
	nanosleep(&t, NULL);
}
/* no IRQ line wired: NULL polls every node on each service() */
static const ulink_host_hal_t hal = { xfer, micros_, delay_ms, NULL };

static void on_event(void *user, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us)
{
	(void)user;
	printf("node %u param %u = %u at %u us\n", node, id, value, t_us);
}

/* .ulf = 32 byte header + image; the host asks for image bytes by offset */
static int read_image(void *src, uint32_t off, uint8_t *buf, uint32_t len)
{
	FILE *f = src;
	return fseek(f, 32 + (long)off, SEEK_SET) == 0 && fread(buf, 1, len, f) == len ? 0 : -1;
}
static void progress(void *user, uint32_t done, uint32_t total)
{
	(void)user;
	fprintf(stderr, "\rflashing %u/%u", done, total);
}

int main(int argc, char **argv)
{
	int fd = open("/dev/i2c-1", O_RDWR);
	if (fd < 0) { perror("/dev/i2c-1"); return 1; }

	static ulink_host_node_t nodes[16];
	ulink_host_t h;
	ulink_host_init(&h, &hal, &fd, nodes, 16);
	ulink_host_on_event(&h, on_event, NULL);

	int found = ulink_host_enumerate(&h);
	for (uint8_t i = 0; i < 16; i++)
		if (nodes[i].present)
			printf("node %u: addr 0x%02x vendor 0x%04x type 0x%04x fw %u.%u.%u\n", i, nodes[i].addr,
			       nodes[i].id.vendor, nodes[i].id.module_type,
			       nodes[i].id.fw_major, nodes[i].id.fw_minor, nodes[i].id.fw_patch);

	/* ./brain flash 0 track_strip-1.2.3.ulf: update node 0 */
	if (argc == 4 && strcmp(argv[1], "flash") == 0 && found > 0) {
		FILE *f = fopen(argv[3], "rb");
		uint8_t header[ULINK_HEADER_LEN];
		if (!f || fread(header, 1, sizeof(header), f) != sizeof(header)) { perror(argv[3]); return 1; }
		int r = ulink_host_flash(&h, (uint8_t)atoi(argv[2]), header, read_image, f, progress, NULL);
		fprintf(stderr, "\n%s (%d)\n", r == ULINK_OK ? "done" : "failed", r);
		return r == ULINK_OK ? 0 : 1;
	}

	uint16_t led = 255;
	ulink_host_set(&h, 0, 32, &led, 1);          /* node 0, param 32 */
	for (;;) {
		ulink_host_service(&h);                   /* events -> on_event */
		delay_ms(NULL, 1);
	}
}
```

Make a `.ulf` from your module's app binary with
`tools/ulf.py pack app.bin -o module.ulf --vendor 0x8000 --module 0x0002 --version 1.0.0`.
The brain checks vendor and module type against the module before erasing anything.

### Module on any MCU

No Arduino: wire the node to your I²C target driver. Call it from the
interrupt when a frame arrives and when the brain reads, and from the main loop.

```c
#include "ulink_node.h"

/* ---- your platform: an I2C target driver, a GPIO, a microsecond timer ---- */
void i2c_target_set_address(uint8_t addr);   /* (re)start the I2C target at addr */
void i2c_target_send(const uint8_t *buf, uint8_t len);
void gpio_irq_drive_low(bool on);            /* true: drive the IRQ line low, false: release */
uint32_t timer_micros(void);
void chip_uid(uint8_t uid[12]);
bool button_pressed(uint8_t i);
void led_set(uint8_t i, bool on);
/* ------------------------------------------------------------------------- */

static void hal_set_address(void *ctx, uint8_t addr) { (void)ctx; i2c_target_set_address(addr); }
static void hal_irq(void *ctx, bool on) { (void)ctx; gpio_irq_drive_low(on); }
static uint32_t hal_micros(void *ctx) { (void)ctx; return timer_micros(); }

static const ulink_target_hal_t hal = {
	hal_set_address, hal_irq, hal_micros,
	NULL,   /* persist_address: store the assigned address in flash (optional) */
	NULL,   /* reset: reboot on SYS_RESET (optional) */
};

static const ulink_desc_t params[] = {
	{ 0,  8, ULINK_T_BOOL, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1, "button" },
	{ 32, 8, ULINK_T_BOOL, ULINK_P_R | ULINK_P_W, 0, 1, "led" },
};

static ulink_node_t node;

/* ---- called by your I2C target interrupt ---- */
void i2c_on_frame(bool general_call, const uint8_t *buf, uint8_t len)   /* STOP or repeated START after a write */
{
	ulink_node_on_receive(&node, general_call, buf, len);
}
void i2c_on_read_request(void)                                          /* the brain reads */
{
	const uint8_t *buf;
	uint8_t len = ulink_node_response(&node, &buf);
	i2c_target_send(buf, len);   /* then 0xFF for any extra byte clocked out */
}

int main(void)
{
	ulink_identity_t id = { 0 };
	id.vendor = 0x8000;
	id.module_type = 0x0002;
	id.hw_rev = 1;
	id.fw_major = 1;
	chip_uid(id.uid);
	ulink_node_init(&node, &hal, NULL, &id, params, 2, 0 /* persisted address, 0: none */);

	bool last[8] = { false };
	for (;;) {
		ulink_node_poll(&node);
		for (uint8_t i = 0; i < 8; i++) {
			bool p = button_pressed(i);
			if (p != last[i]) {
				last[i] = p;
				ulink_node_post(&node, i, p);
			}
		}
		/* ulink_node_take_dirty() clears a bit the I2C interrupt may set:
		 * build with ULINK_CRITICAL_BEGIN/END defined (e.g. __disable_irq/__enable_irq) */
		uint8_t pid;
		while (ulink_node_take_dirty(&node, &pid))
			if (pid >= 32 && pid < 40)
				led_set((uint8_t)(pid - 32), ulink_node_value(&node, pid) != 0);
	}
}
```

Clock stretching: `ulink_node_response()` is ready as soon as the frame was
received, so a target that answers from its read-request interrupt doesn't
need to stretch.

### Parameter reference

| Type | Values |
|---|---|
| `ULINK_T_U16` | `min..max` |
| `ULINK_T_S16` | `min..max`, compared as `int16_t` |
| `ULINK_T_BOOL` | 0 / 1 |
| `ULINK_T_BITS16` | 16 flags in one value, no range check |
| `ULINK_T_ENUM` | `min..max` choices |
| `ULINK_T_TRIGGER` | an action: any write fires it, no range check |

| Flag | Meaning |
|---|---|
| `ULINK_P_R` / `ULINK_P_W` | the brain can read / write it |
| `ULINK_P_NOTIFY` | can send events when it changes |
| `ULINK_P_NOTIFY_ON` | sends them from power up (else the brain enables them with `notify()`) |
| `ULINK_P_LATCHED` | a write is staged until `latch()` |

Ids are `0..63` and unique per module. `vendor` + `module_type` say what the
module is: `0x8000..0xFFFE` are free for DIY use; registered ids are in
[MODULES.md](MODULES.md).

## Build and test (host)

```console
make test        # protocol tests on the simulated bus, ASan + UBSan
make tools-test  # .ulf packer round trip against the C decoder
make cpp-check   # C++ wrapper builds as C++11
```

## Using it in a firmware tree

Add the repo as a git submodule, as uCtrl does in `module/link/uLink`:

```console
$ git submodule add https://github.com/midilab/uLink.git module/link/uLink
```

Arduino and PlatformIO compile every source under a sketch's `src/`. The
host-only sources (tests, simulator) are wrapped in `#if !defined(ARDUINO)`, so
they compile to nothing there. Firmware uses `src/`, `cpp/` and `hal/arduino/`.

## Status

| Part | State |
|---|---|
| spec v0.1 | draft, implemented and tested on the simulator |
| host / node / boot cores | tested on the simulator: 16-node random enumeration ×300, forced collisions, events/acks, latch, flash with power loss and bus stalls |
| Arduino host HAL | written, not yet run on an ESP32-S3 |
| PY32 node + bootloader port | **blocked on the phase 0 silicon test** (I²C slave + stretching, general call, VTOR, flash IAP, code size) |
| uCtrl integration (brain) | `uCtrl/module/link`: `plugLink()` on din/dout/ain, tested end to end on the simulator (`make uctrl-test`). ESP32 task path not yet run on hardware |
| uCtrl integration (expander) | `initLinkNode()` + `exportDin/Dout/Ain()` + `param()` over Arduino Wire target mode, tested on the host. PY32 build waits on phase 0 |
