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

## Usage sketch (brain, uCtrl-free)

```cpp
#include "uLink/hal/arduino/ULinkWire.hpp"

ulink::HostN<8> busA;
ulink::WireBus wireA;

void onEvent(void *, uint8_t node, uint8_t id, uint16_t value, uint32_t t_us) {
  // a button on a track_strip: id 0..23, value 0/1, t_us = when it was pressed
}

void setup() {
  Wire.begin(SDA_A, SCL_A, 400000);
  Wire.setTimeOut(5);
  ulink::beginWireHost(busA, wireA, Wire, IRQ_A);
  busA.onEvent(onEvent);
  busA.enumerate();
}

void loop() {
  busA.service();                       // reads events only while IRQ is low
  int strip = busA.find(0x0010);
  if (strip >= 0) busA.set(strip, 32, 255);   // first LED on
}
```
