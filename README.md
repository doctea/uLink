# uLink

The brain ↔ expander protocol of [uMODULAR](https://github.com/midilab/uMODULAR) v2.
Any brain can drive any uMODULAR module over I²C. Modules describe their own
parameters, change their outputs on a clock edge, report timestamped events, and
can be reflashed in the field over the same two wires.

- **[PROTOCOL.md](PROTOCOL.md)** — the spec. This is the contract; the code is the reference implementation.
- **[MODULES.md](MODULES.md)** — `vendor` / `module_type` registry, how to add a module, and the rules for building one.

```cpp
uLink.setParam(CV, CV16_OUT + 3, pitch);              // which module, which parameter, value
uint16_t held = uLink.getParam(STRIP, STRIP_BUTTON + 5);
```

## Layout

| Path | What |
|---|---|
| `src/ulink.h` | frame layout, command ids, codecs, CRCs (shared) |
| `modules/` | **contracts**: one header per module type, shared by the brain and the module's firmware |
| `hal/arduino/ULinkArduino.hpp` | `ulink::Link`, the API above for any Arduino core, brain and module |
| `src/ulink_brain.*` | the same for the brain in plain C, for any other framework |
| `src/ulink_host.*` | one bus: enumeration, params, events, clock, firmware update |
| `src/ulink_node.*` | expander app: parameter table, event queue, IRQ, SYNC |
| `src/ulink_boot.*` | expander bootloader core (flash over a HAL) |
| `src/ulink_target.*` | framing + SYS/ADDR shared by node and bootloader |
| `cpp/ULink.hpp` | C++11 wrapper over the host and the node |
| `hal/arduino/ULinkWire.hpp` | Arduino `TwoWire` as the bus, both ends (untested on hardware) |
| `hal/py32/` | PY32F003 node port on CMSIS registers (compiled and tested on a model, never run on hardware) |
| `hal/posix_sim/` | simulated bus for tests (wired-AND collisions, NOR flash, reboots, stalls) |
| `tools/ulf.py` | pack / inspect `.ulf` firmware files |

`src/` is C99 with no allocation and no platform dependency. A port provides
one `xfer()` function on the host, and `set_address`/`irq`/`micros`/`line` (plus
flash ops for the bootloader) on a node.

## How it works

A **brain** (the host: your instrument's main MCU) talks to **modules** (nodes:
a small MCU on each board) over I²C, plus one wire, **pin 3**. The brain decides
what pin 3 is on each port: `SYNC`, a clock pulse to the modules, or `IRQ`, a
request from the modules. Modules never drive it before the brain allows it.

- **Parameters.** A module is a list of up to 128 parameters (ids `0..127`, 16-bit
  values), and its **contract** names them: `STRIP_BUTTON` 0..23, `STRIP_LED` 32..55...
  The brain checks that the module really offers them. Those flagged `NOTIFY` send
  **events** when they change.
- **No waiting.** The brain keeps every value. `setParam()` marks it as changed and
  returns, `getParam()` gives the last one known. A background task sends what
  changed, up to 16 values in one frame.
- **Nothing gets lost.** A module that restarted gets its values and the clock position
  back. A module counts the frames that reach it damaged, and the brain sends the values again.
- **Events.** A module queues each change with a timestamp and holds IRQ low
  until the brain has read them all. The brain reads only when IRQ is low, so
  an idle bus costs nothing. On a port without IRQ, input modules are polled.
- **Addresses.** None to configure. On `enumerate()` the brain finds every
  module, separates modules that picked the same temporary address, and gives
  each one a fixed address keyed by its chip's unique id.
- **Sync.** While the clock runs, clocked values are sent one tick ahead and wait in the
  module. The SYNC pulse, raised first thing in the clock's tick, applies them on
  every module at the same instant, however busy the bus is. See [Exact outputs](#exact-outputs-sync).
- **Updates.** A module with the uLink bootloader can be reflashed by the brain
  from a `.ulf` file (SD card, UART, network...).

| Role | Use | Port it to a new platform with |
|---|---|---|
| brain or module, Arduino | `ulink::Link` in `hal/arduino/ULinkArduino.hpp` | nothing: `TwoWire` is the port |
| brain or module, uCtrl | `uCtrl.link`, the same functions | nothing |
| brain, anything else | `src/ulink_brain.h` | one `xfer()`: write, then repeated START + read. With threads, also a lock |
| module, anything else | `src/ulink_node.h` | `set_address`, `irq`, `micros`, `line` + calls from your I²C target interrupt |

Compile `src/*.c` with your firmware (C99, no allocation, no dependencies).

## Exact outputs: SYNC

On a brain whose I2C-A port has `SYNC` on pin 3, here with
[uClock](https://github.com/midilab/uClock):

```cpp
// uClock callback, once per tick
void onTick(uint32_t tick)
{
  digitalWrite(SYNC_PIN, HIGH);                      // first of all: this is the moment of the tick
  uLink.tick(tick);
  uLink.setParam(CV, CV16_OUT, nextPitch(tick + 1));  // what plays at the next tick
  uLink.setParam(GATES, GATE16_ALL, nextGates(tick + 1));
  digitalWrite(SYNC_PIN, LOW);                       // high for at least 2 us
}

void play()
{
  uLink.clock(true, 96, 0);                           // runs at 96 ticks per quarter note, the next tick is 0
  uLink.setParam(CV, CV16_OUT, nextPitch(0));
  uLink.setParam(GATES, GATE16_ALL, nextGates(0));
  uLink.service();                                    // sent before the first tick
  uClock.start();
}

void stop()
{
  uClock.stop();
  uLink.clock(false);                                 // from here on everything plays at once
  uLink.setParam(GATES, GATE16_ALL, 0);
}
```

Raise the pin before any other work, so the work can't delay the edge. uClock calls
`setOnSync()` and `setOnStep()` callbacks before `setOnOutputPPQN()` in the same tick:
keep those short.

Only parameters with the `ULINK_P_SYNC` flag wait for the edge. LEDs, settings and single
gates apply on arrival, and are sent after the clocked values.

On the module, one callback loads the hardware and one fires it, both in the interrupt:

```cpp
void onLoad(uint8_t param, uint16_t value) { dacWriteBuffer(param, value); }
void onFire(uint32_t tick)                 { ldacPulse(); }

uLink.setLoadCallback(onLoad);
uLink.setFireCallback(onFire);
uLink.setCallback(onParam);                           // live values only: load and fire them here
```

## Examples

Mix them freely: a uCtrl brain drives a bare-metal module and a Raspberry Pi drives an
Arduino module, because they all speak the same protocol and share the contracts.

| | Brain | Module |
|---|---|---|
| Arduino | [Arduino brain](#brain-on-arduino) | [Arduino module](#module-on-arduino) |
| uCtrl | [uCtrl](#uctrl) | [uCtrl](#uctrl) |
| anything else | [Linux brain + firmware update](#brain-on-linux-raspberry-pi) | [any MCU module](#module-on-any-mcu) |

The Arduino examples expect this repo in the sketch's `src/` folder
(`git submodule add https://github.com/midilab/uLink.git src/uLink`).

### Brain on Arduino

ESP32, RP2040, Teensy, STM32duino... On the ESP32 every bus gets its own task. On the
others `run()` does the transfers, so call it often.

```cpp
#include <Arduino.h>
#include <Wire.h>
#include "src/uLink/hal/arduino/ULinkArduino.hpp"
#include "src/uLink/modules/track_strip.h"
#include "src/uLink/modules/gate16.h"

ulink::Link uLink;                        // not "link": the ESP32 has a function of that name
enum { GATES, STRIP };                    // link ids: the order of the plug() calls

// a module changed one of its parameters. runs from uLink.run()
void onParam(uint8_t id, uint8_t param, uint16_t value)
{
  if (id == STRIP && param < STRIP_BUTTON + STRIP_COUNT) {
    uint8_t button = param - STRIP_BUTTON;
    uLink.setParam(STRIP, STRIP_LED + button, value ? 255 : 0);
    uLink.setParam(GATES, GATE16_GATE + (button & 15), value);
  }
}

void setup()
{
  Wire.begin();                           // pins, clock and a finite timeout are yours
  Wire.setClock(400000);
  Wire1.begin();
  Wire1.setClock(400000);

  uLink.addBus(&Wire, 15, LINK_SYNC);      // pin 3 is SYNC: an output
  uLink.addBus(&Wire1, 16, LINK_IRQ);      // pin 3 is IRQ. Without a pin the bus is polled
  uLink.plug(LINK_GATE16);                 // on whichever bus it is
  uLink.plug(LINK_TRACK_STRIP);
  uLink.setCallback(onParam);
  uLink.init();                            // finds the modules
}

void loop()
{
  uLink.run();
}
```

- Two modules of one type: `plug()` twice.
- A missing module keeps its id and gets its values when it appears. `state(id)` tells
  you, `scan()` finds one that was plugged in later.
- Other chips on the bus: `skip(bus, addresses, count)` before `init()`.

### Module on Arduino

The same class and the same calls. Its only link is the brain. Any core whose `Wire`
supports target mode: RP2040, STM32duino, ESP32... Most of these don't receive the I²C
general call. The only thing they miss is moving off an address on the brain's skip list.

```cpp
#include <Arduino.h>
#include <Wire.h>
#include "src/uLink/hal/arduino/ULinkArduino.hpp"
#include "src/uLink/modules/track_strip.h"

ulink::Link uLink;
const uint8_t BUTTON_PINS[4] = { 2, 3, 4, 6 };
const uint8_t LED_PINS[4]    = { 7, 8, 9, 10 };

// the brain set a parameter
void onParam(uint8_t, uint8_t param, uint16_t value)
{
  if (param >= STRIP_LED && param < STRIP_LED + 4)
    digitalWrite(LED_PINS[param - STRIP_LED], value ? HIGH : LOW);
}

void setup()
{
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(BUTTON_PINS[i], INPUT_PULLUP);
    pinMode(LED_PINS[i], OUTPUT);
  }
  uLink.beModule(&Wire, 5, LINK_TRACK_STRIP);   // 5: the pin on bus pin 3
  uLink.setCallback(onParam);
  uLink.init();                                 // answers from here on. No Wire.begin()
}

void loop()
{
  uLink.run();
  for (uint8_t i = 0; i < 4; i++)              // only a change is sent
    uLink.setParam(LINK_BRAIN, STRIP_BUTTON + i, digitalRead(BUTTON_PINS[i]) == LOW);
}
```

The unique id is read from the chip on STM32, PY32, RP2040 and ESP32. On others call
`uLink.setUid()` with 12 bytes that differ on every board, after `beModule()`.

### uCtrl

[uCtrl](https://github.com/midilab/uCtrl) carries this repo as a submodule.
`uCtrl.initLink()` creates `uCtrl.link`, which has the functions of `ulink::Link`, and
`uCtrl.init()` and `uCtrl.run()` do the rest. See *Link* in the uCtrl README.

### Brain on Linux (Raspberry Pi)

No Arduino: `ulink_brain.h` has the same functions in C, and the port is one `xfer()`,
here on `/dev/i2c-N`. This one also updates a module's firmware: `./brain flash module.ulf`.

```c
/* cc -std=c99 -IuLink brain_linux.c uLink/src/ulink_common.c uLink/src/ulink_host.c uLink/src/ulink_brain.c -o brain */
#define _POSIX_C_SOURCE 200809L
#include <fcntl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <time.h>
#include <string.h>
#include "src/ulink_brain.h"
#include "modules/track_strip.h"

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
/* no IRQ line wired: NULL polls every input module each host.poll_us (2 ms) */
static const ulink_host_hal_t hal = { xfer, micros_, delay_ms, NULL };

static ulink_brain_t brain;
enum { STRIP };                          /* link ids: the order of the plug calls */

static void on_param(void *user, uint8_t link, uint8_t param, uint16_t value)
{
	(void)user;
	printf("link %u param %u = %u\n", link, param, value);
	if (link == STRIP && param < STRIP_BUTTON + STRIP_COUNT)
		ulink_brain_set(&brain, STRIP, (uint8_t)(STRIP_LED + param), value ? 255 : 0);
}

/* .ulf = 32 byte header + image; the host asks for image bytes by offset */
static int read_image(void *src, uint32_t off, uint8_t *buf, uint32_t len)
{
	FILE *f = src;
	return fseek(f, 32 + (long)off, SEEK_SET) == 0 && fread(buf, 1, len, f) == len ? 0 : -1;
}

int main(int argc, char **argv)
{
	int fd = open("/dev/i2c-1", O_RDWR);
	if (fd < 0) { perror("/dev/i2c-1"); return 1; }

	static ulink_host_node_t nodes[16];
	static ulink_host_t host;
	static ulink_link_t strip;
	ulink_host_init(&host, &hal, &fd, nodes, 16);
	ulink_brain_init(&brain, NULL, NULL);          /* one thread: no lock needed */
	ulink_brain_add_bus(&brain, &host);
	ulink_brain_plug(&brain, &strip, &LINK_TRACK_STRIP);
	ulink_brain_on_param(&brain, on_param, NULL);
	printf("%d modules\n", ulink_brain_scan(&brain));

	/* ./brain flash track_strip-1.2.3.ulf */
	if (argc == 3 && strcmp(argv[1], "flash") == 0) {
		FILE *f = fopen(argv[2], "rb");
		uint8_t header[ULINK_HEADER_LEN];
		if (!f || fread(header, 1, sizeof(header), f) != sizeof(header)) { perror(argv[2]); return 1; }
		int r = ulink_brain_flash(&brain, STRIP, header, read_image, f, NULL, NULL);
		printf("%s (%d)\n", r == ULINK_OK ? "done" : "failed", r);
		return r != ULINK_OK;
	}

	for (;;) {
		ulink_brain_service(&brain, 0);            /* the bus: here or in a thread of its own */
		while (ulink_brain_poll(&brain)) {}        /* the callbacks */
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
#include "src/ulink_node.h"
#include "modules/track_strip.h"

/* ---- your platform: an I2C target driver, a GPIO, a microsecond timer ---- */
void i2c_target_set_address(uint8_t addr);   /* (re)start the I2C target at addr */
void i2c_target_send(const uint8_t *buf, uint8_t len);
void gpio_irq_drive_low(bool on);            /* true: drive bus pin 3 low, false: release */
void gpio_sync_enable(bool on);              /* interrupt on the rising edge of bus pin 3 */
uint32_t timer_micros(void);
void chip_uid(uint8_t uid[12]);
bool button_pressed(uint8_t i);
void led_set(uint8_t i, uint16_t brightness);
/* ------------------------------------------------------------------------- */

static void hal_set_address(void *ctx, uint8_t addr) { (void)ctx; i2c_target_set_address(addr); }
static void hal_irq(void *ctx, bool on) { (void)ctx; gpio_irq_drive_low(on); }
static uint32_t hal_micros(void *ctx) { (void)ctx; return timer_micros(); }
static void hal_line(void *ctx, uint8_t role) { (void)ctx; gpio_sync_enable(role == ULINK_LINE_SYNC); }

static const ulink_target_hal_t hal = {
	hal_set_address, hal_irq, hal_micros,
	NULL,   /* persist_address: store the assigned address in flash (optional) */
	NULL,   /* reset: reboot on SYS_RESET (optional) */
	hal_line, /* pin 3 changes role. NULL: this module can't use SYNC */
};

static ulink_node_t node;

/* ---- called by the pin 3 interrupt, above the I2C one in priority ---- */
void gpio_on_sync(void) { ulink_node_sync(&node); }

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
	id.hw_rev = 1;
	id.fw_major = 1;
	chip_uid(id.uid);
	ulink_node_init(&node, &hal, NULL, &id, &LINK_TRACK_STRIP, 0 /* persisted address, 0: none */);
	/* exact outputs: ulink_node_on_stage() loads the hardware, on_sync of ulink_node_set_callbacks() fires it */

	bool last[STRIP_COUNT] = { false };
	for (;;) {
		ulink_node_poll(&node);
		for (uint8_t i = 0; i < STRIP_COUNT; i++) {
			bool p = button_pressed(i);
			if (p != last[i]) {
				last[i] = p;
				ulink_node_post(&node, (uint8_t)(STRIP_BUTTON + i), p);
			}
		}
		/* ulink_node_take_dirty() clears a bit the I2C interrupt may set:
		 * build with ULINK_CRITICAL_BEGIN/END defined (e.g. __disable_irq/__enable_irq) */
		uint8_t pid;
		while (ulink_node_take_dirty(&node, &pid))
			if (pid >= STRIP_LED && pid < STRIP_LED + STRIP_COUNT)
				led_set((uint8_t)(pid - STRIP_LED), ulink_node_value(&node, pid));
	}
}
```

Clock stretching: `ulink_node_response()` is ready as soon as the frame was
received, so a target that answers from its read-request interrupt doesn't
need to stretch.

### Parameter reference

For a contract of your own, see *A new module* in [MODULES.md](MODULES.md).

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
| `ULINK_P_NOTIFY_ON` | sends them from power up |
| `ULINK_P_SYNC` | waits for the SYNC edge while the clock runs |

Ids are `0..127` (`ULINK_NODE_MAX_PARAMS`) and unique per module. `vendor` + `module_type` say what the
module is: `0x8000..0xFFFE` are free for DIY use; registered ids are in
[MODULES.md](MODULES.md).

## Build and test (host)

```console
make test        # protocol and brain on the simulated bus, ASan + UBSan
make arduino-test # ulink::Link, both ends, on a stub of the Arduino API
make uctrl-test  # uCtrl.link, with a uCtrl checkout next to this repo
make tools-test  # .ulf packer round trip against the C decoder
make cpp-check   # C++ wrapper builds as C++11
make py32-test   # the PY32 port against a model of its I2C peripheral
```

## Using it in a firmware tree

Add the repo as a git submodule, as uCtrl does in `module/link/uLink`:

```console
$ git submodule add https://github.com/midilab/uLink.git module/link/uLink
```

Arduino and PlatformIO compile every source under a sketch's `src/`. The
host-only sources (tests, simulator) are wrapped in `#if !defined(ARDUINO)`, so
they compile to nothing there. Firmware uses `src/`, `cpp/`, `modules/` and `hal/arduino/`.

## Status

| Part | State |
|---|---|
| spec v0.2 | draft, implemented and tested on the simulator |
| host / node / boot cores | tested on the simulator: 16-node random enumeration ×300, forced collisions, events/acks, SYNC and staging, skipped addresses, flash with power loss and bus stalls |
| brain (`ulink_brain`) | tested on the simulator: restarts, damaged frames, unplugged and updated modules, changes in the middle of a transfer |
| `ulink::Link` (Arduino) | both ends tested against each other on a stub. The ESP32 tasks compile for the ESP32-S3, **not yet run on one** |
| contracts (`modules/`) | drafts until each module's firmware lands. Open on the CV modules: the unit of a CV and the list of ranges |
| PY32 node port (`hal/py32`) | compiles for the PY32F003, tested on a model of the I²C peripheral. **Never run on silicon.** Open: replies at 400 kHz with stretching, general call, SYNC under load |
| PY32 bootloader port | not started, waits on the phase 0 silicon test (VTOR, flash IAP). First boards are flashed over SWD |
| uCtrl | `uCtrl.link` passes everything on to `ulink::Link`, tested on the host in both roles |
