# uLink protocol — v0.2 (draft)

uLink is how a **host** (the brain) talks to **nodes** (expander modules) over
I²C. It is the contract between any brain and any uMODULAR module. The C library
in this repo is the reference implementation. This document is the authority.

Design goals, in order:

1. **Exact timing.** Outputs change on a hardware edge from the brain's clock,
   so traffic on the bus can't move them. Inputs are event-driven through a
   shared IRQ line, timestamped at the edge, and never lost silently.
2. **Self-describing.** A host can drive a module it has never seen by reading
   its parameter table. No per-module driver is needed on the brain.
3. **Small.** A node fits a `PY32F003` (8 KB RAM). The bootloader fits in 4 KB.
4. **Field-updatable.** A host can reflash any node over the same two wires.

Lessons taken from prior art: monome *ii* (I²C in eurorack, never standardized →
fragmentation), Adafruit *seesaw* (MCU-as-I²C-peripheral, 2-level addressing),
*HID-over-I²C* (level-triggered shared interrupt, read acknowledges),
*SMBus* (PEC CRC-8, address resolution), *CANopen* (object dictionary).

All multi-byte fields are **little-endian**.

---

## 1. Physical layer

| Item | Rule |
|---|---|
| Bus | I²C, Standard/Fast mode (100/400 kHz). Clock stretching allowed. |
| Pin 3 | One extra wire next to SDA and SCL. The host decides what it is on each port: `SYNC` or `IRQ`. |
| Pull-ups | Host only (see uMODULAR ARCHITECTURE: 1.2 kΩ). |
| General call | Nodes **must** accept the general-call address `0x00` (used by `EVICT`). |
| Other chips | The bus is for uLink nodes only. If a brain has other chips on it, the host skips their addresses (§2). |

### Pin 3: `SYNC` or `IRQ`

| Port | Driven by | Meaning |
|---|---|---|
| `SYNC` (uMODULAR I2C-A) | host, push-pull, idle low | **rising edge = one clock tick**, high for 2 µs or longer |
| `IRQ` (uMODULAR I2C-B) | nodes, open-drain, active-low, level-triggered | a node has events waiting |
| none | — | the host polls; there are no staged outputs |

**A node never drives pin 3 until the host has enabled it** with `SYS_LINE`
(§4.0). After power-up and after every reset the pin is an input. This makes
every module safe in every port: an input module in a SYNC port is polled, and an
output module in an IRQ port applies values when they arrive.

**SYNC.** The host raises the line as the first thing in its clock's tick, before
any other work and never after a bus transfer. Late edges are late for every module
alike, so they stay aligned with each other. A node takes the edge in its highest-priority
interrupt, above I²C. Nodes need no crystal and no clock of their own: the edge
is the clock. Because it has its own wire, the edge is exact while the bus is busy.

**IRQ.** A node holds IRQ low **while its event queue is non-empty**. A host that
sees IRQ low reads events until IRQ is released. A missed edge cannot lose an
event, because the line stays low until the queue is drained. Several buses may
share one IRQ input on the host, but then each low level costs a read on every
bus, so don't share the line of a bus with tight timing.

## 2. Addresses

| Range | Use |
|---|---|
| `0x00` | general call (`EVICT` only) |
| `0x10`–`0x3B` | **assigned** addresses (handed out by the host, persisted by the node) |
| `0x40`–`0x4F`, `0x58`–`0x67` | **dynamic** pool (32 addresses), used before assignment |
| everything else | reserved: `0x3C/3D` OLEDs, `0x50–57` EEPROMs, `0x68` RTC/IMU, `0x70–77` muxes |

A node with no assigned address picks a dynamic address on its own:

```
h = 2166136261 ^ (seed × 0x9E3779B9)            seed = 0 at power-up
for b in UID[0..11]:  h = (h ^ b) × 16777619     (32-bit FNV-1a)
h ^= h >> 16;  h ^= h >> 8
addr = DYN[h mod 32]                             DYN = 0x40..0x4F, 0x58..0x67
```

The hash must be **non-linear** in the UID. With a CRC, two UIDs whose CRCs are
equal collide for every seed, so a re-roll could never separate them. MCUs with
a longer unique ID use its first 12 bytes.

**Addresses to skip.** A brain with other chips on the bus gives the host a list
of up to 16 addresses. The host never sends anything to them and never assigns
them. A node that happens to sit on one of them would be invisible, so the host
first broadcasts `EVICT` with that list and those nodes move away (§4.1).

## 3. Framing

### Request (host → node, an I²C write)

```
[cmd] [len] [payload: len bytes] [pec]
```

- `cmd` = `service << 4 | command`.
- `len` ≤ `ULINK_MAX_PAYLOAD` (68). Whole frames stay ≤ 72 bytes, which fits the
  default Wire buffers of ESP32, Teensy and RP2040 (AVR's 32-byte buffer must be raised).
- `pec` = CRC-8 (poly `0x07`, init `0x00`, SMBus PEC) over
  `addr_w, cmd, len, payload…`, where `addr_w = addr << 1` (`0x00` for general call).

### Response (node → host, an I²C read)

```
[result] [cmd] [len] [payload: len bytes] [pec]
```

- `cmd` echoes the request this response answers.
- `pec` = CRC-8 over `addr_r, result, cmd, len, payload…` with `addr_r = addr << 1 | 1`.
- The host reads `4 + expected_max_len` bytes. A node sends `0xFF` past the end of its frame.

Every request replaces the node's prepared response. The response `result` is
the outcome of *that* request and `cmd` echoes it:

- a **query** command (marked **Q** below) that succeeds carries its own payload;
- every other command, and every failed request, carries a `SYS_STATUS`
  payload (5 bytes). A host can confirm any write by reading once, and must
  always read at least 5 payload bytes.

`SYS_STATUS` itself does not overwrite `last_cmd`/`last_result`, so polling it
never hides the outcome of the command being polled for.

A request with a bad PEC, bad length or unknown command is not executed. The
node prepares `SYS_STATUS` with `last_result` set to the error. A read with no
request in front of it returns the prepared response again (by default,
`SYS_STATUS`).

The usual transaction is *write request → repeated START → read response*. The
node must have its response ready when the read address is matched, so it
processes the request on the repeated START (or STOP). Clock stretching may
cover that window.

Two nodes answering at the same address drive SDA as wired-AND. Their bytes
merge, and the PEC (which includes distinct UIDs or payloads) fails. **A PEC
failure on a read is how a host detects an address collision.**

### Result codes

| Code | Name | Meaning |
|---|---|---|
| 0 | `OK` | |
| 1 | `BUSY` | an operation is in progress (flash); poll `SYS_STATUS` |
| 2 | `BAD_CMD` | unknown service/command |
| 3 | `BAD_LEN` | length wrong for the command |
| 4 | `BAD_ARG` | argument out of range |
| 5 | `BAD_PEC` | request PEC mismatch, command ignored |
| 6 | `DENIED` | read-only/write-only parameter, wrong key, wrong mode, pin 3 role not supported |
| 7 | `BAD_IMAGE` | firmware image rejected (header, CRC, type) |
| 8 | `FLASH_ERR` | flash erase/program failed |

## 4. Services

| svc | Name | Present in |
|---|---|---|
| 0 | `SYS` | app, bootloader |
| 1 | `ADDR` | app, bootloader |
| 2 | `PARAM` | app |
| 3 | `EVENT` | app |
| 4 | `BOOT` | bootloader only (an app answers `BAD_CMD`) |
| 5 | `CLOCK` | app |

### 4.0 `SYS`

| cmd | Name | Q | Request payload | Response payload |
|---|---|---|---|---|
| `0x00` | `STATUS` | Q | — | `flags u8, evt_count u8, last_cmd u8, last_result u8, drops u8, damaged u8` |
| `0x01` | `IDENTIFY` | Q | — | see below (24 bytes) |
| `0x02` | `RESET` | | `key u16 = 0x5AFE` | |
| `0x03` | `ENTER_BOOT` | | `key u16 = 0xB007` | |
| `0x04` | `LINE` | | `role u8`: 0 off, 1 `IRQ`, 2 `SYNC` | app only |

`flags`: bit0 `EVT_PENDING`, bit1 `BOOTLOADER`, bit2 `ASSIGNED`,
bit3 `APP_VALID` (bootloader only), bit4 `BUSY`, bit5 `OUTPUTS_OFF`,
bit6 `LINE` (the host has sent `LINE` since the node started).

- `LINE` gives pin 3 its role on this node. A node without the matching `caps`
  bit answers `DENIED` and leaves the pin alone. The host sends `LINE` to every node,
  with 0 when the node gets no role. A reset clears the role and the flag: a host that sees
  the `LINE` flag cleared knows the node restarted, and sends `LINE`, `CLOCK_SET`
  and all values again.
- `damaged` counts the requests that arrived with a bad PEC or length, and wraps at 256.
  Most writes read no answer, so this is how the host learns that one was lost: when the
  count moved, it sends the node's values again.
- `OUTPUTS_OFF`: the module holds its outputs disabled, usually because its rack
  supply is missing. Any host can show this without knowing the module.

`IDENTIFY` payload:

| Off | Field | |
|---|---|---|
| 0 | `proto u8` | `2` |
| 1 | `flags u8` | same as `STATUS` |
| 2 | `vendor u16` | `0x0001` = midilab / uMODULAR |
| 4 | `module_type u16` | registry in `MODULES.md` |
| 6 | `hw_rev u8` | |
| 7 | `fw_major u8, fw_minor u8, fw_patch u8` | |
| 10 | `uid[12]` | MCU unique ID |
| 22 | `groups u8` | number of parameter descriptor groups |
| 23 | `caps u8` | bit0 `IRQ` (has parameters that notify), bit1 `SYNC` (can take pin 3 as SYNC), bit2 `BOOT` (has a uLink bootloader) |

### 4.1 `ADDR`

| cmd | Name | Request payload | Effect |
|---|---|---|---|
| `0x10` | `RELEASE` | — | forget the assigned address, go dynamic (seed 0) |
| `0x11` | `REROLL` | `seed u8` | go dynamic with this seed |
| `0x12` | `ASSIGN` | `uid[12], addr u8` | **only the node whose UID matches** takes `addr` and persists it |
| `0x14` | `EVICT` | `seed u8, addr[1..16]` | **general call, no response.** A node whose address is in the list goes dynamic |

Writes are safe during a collision, because every node at the address receives
them. That is why `ASSIGN` carries the UID and `REROLL` needs none. Every
address change takes effect **after** the current transaction ends.

`EVICT` reaches a node without touching the address it sits on. The node tries
`seed`, `seed + 1`, … until the address it gets is not in the list. A host sends it
before every scan round, because a re-roll can land on a skipped address again.
The bootloader obeys it too. Its command code is even, because a general-call
second byte with bit 0 set has a reserved meaning in the I²C spec.

### 4.2 `PARAM`

A node's state is a flat table of up to 256 **parameters** (`id u8`). Each holds
a 16-bit value. Parameters are described in **groups** of consecutive ids that
share a type.

| cmd | Name | Q | Request | Response |
|---|---|---|---|---|
| `0x20` | `DESC` | Q | `group u8` | descriptor (16 bytes) |
| `0x21` | `GET` | Q | `id u8, count u8` (≤ 32) | `count × u16` |
| `0x22` | `SET` | | `id u8, count × u16` (≤ 32) | |
| `0x23` | `NOTIFY` | | `id u8, count u8, on u8` | |
| `0x24` | `SET_MASK` | | `id u8, mask u16, values u16…` | |
| `0x25` | `STAGE` | | same as `SET_MASK` | |

Descriptor:

| Off | Field |
|---|---|
| 0 | `first_id u8` |
| 1 | `count u8` |
| 2 | `type u8`: 0 `U16`, 1 `S16`, 2 `BOOL`, 3 `BITS16`, 4 `ENUM`, 5 `TRIGGER` |
| 3 | `flags u8`: bit0 `R`, bit1 `W`, bit2 `NOTIFY` (can notify), bit3 `SYNC` (can be staged), bit4 `NOTIFY_ON` (notifying by default) |
| 4 | `min u16` |
| 6 | `max u16` |
| 8 | `name[8]` ASCII, zero-padded, optional |

- `SET` on a non-`W` id, or `GET` on a non-`R` id → `DENIED`; the whole request is rejected.
- A `SET` value outside `[min, max]` (signed comparison for `S16`) → `BAD_ARG`.
- `SET` and `SET_MASK` apply at once. In `SET_MASK`, bit *i* of `mask` means that a
  value for `id + i` follows, lowest bit first: up to 16 scattered values in one frame.
- `STAGE` stores the values and applies them all on the **next SYNC edge**. It is
  `DENIED` for a parameter without the `SYNC` flag, and on a node whose pin 3 is
  not `SYNC`, because no edge would ever apply it.
- A newer write replaces a value that is still staged, live or not.
- **A frame is applied whole or not at all.** One bad id or value rejects all of it,
  and an edge that arrives while a `STAGE` frame is being processed applies none of it.
- A node may expose the same outputs twice, as single `BOOL`s and as one `BITS16`
  mask. A write to either updates both. Only the mask can be staged. A live write to one
  `BOOL` also changes that bit in a mask that is waiting, so the next edge doesn't undo it.
- `NOTIFY` turns events on or off for ids that have the `NOTIFY` flag. Others are ignored.

### 4.3 `EVENT`

A node with notifying parameters queues an **event** every time one of them
changes. The timestamp is taken when the change happened (the edge), not when the
host reads it.

| cmd | Name | Q | Request | Response |
|---|---|---|---|---|
| `0x30` | `READ` | Q | `max u8` (≤ 12), `ack u8` | `seq u8, now u16, n u8, n × {id u8, value u16, t u16}` |

- Time unit: **1 tick = 100 µs**, 16-bit, wraps every 6.55 s. The host recovers
  the event time as `t_host = read_time − (now − t) × 100 µs` (mod 2¹⁶). No clock
  sync is needed.
- **Reliable delivery.** `seq` numbers each non-empty batch (1–255, skipping 0).
  The host echoes the last good `seq` in `ack` of its next `READ`. If `ack`
  matches the batch the node last sent, the node drops that batch and builds a
  new one. Otherwise it resends the same batch. A host that fails a PEC retries
  with the old `ack` and gets the same events again. An empty batch has `seq = 0`.
- IRQ is held low while the queue (not counting the batch in flight) is non-empty.
- On overflow the newest event is dropped and `SYS_STATUS.drops` counts it
  (saturating).

### 4.4 `BOOT` (bootloader only)

Flash layout (`PY32F003x8`, 64 KB):

| Region | Address | Size |
|---|---|---|
| bootloader | `0x08000000` | 4 KB, write-protected |
| image header | `0x08001000` (`app_base`) | `max(0x100, page)` reserved, header is 32 B |
| app image (vector table first) | `0x08001100` | up to `image_max` |
| node config (persisted address) | last flash page | 1 page |

| cmd | Name | Q | Request | Response |
|---|---|---|---|---|
| `0x40` | `INFO` | Q | — | `boot_ver u8, page u16, app_base u32, image_max u32, t_page_ms u8` |
| `0x41` | `BEGIN` | | `key u16 = 0xB007` | erase the header: the current app is now invalid |
| `0x42` | `WRITE` | | `offset u32, data[1..64]` | append to the image |
| `0x43` | — | | | reserved |
| `0x44` | `COMMIT` | | `header[32]` | flush, check, write the header **last** |
| `0x45` | `RUN` | | — | reset into the app (`DENIED` without a valid app) |

`offset` is relative to the image start (`app_base + max(0x100, page)`).
`WRITE` chunks are **sequential** and never cross a page: the node buffers them
and erases + programs a page once it is full. `COMMIT` flushes the last partial
page, checks the image CRC-32 over the flash, then writes the header.

Deferred operations (`BEGIN`, a page-completing `WRITE`, `COMMIT`) run in the
node's main loop, never in the I²C ISR. While one runs:

- the request that started it is answered `OK` with `STATUS.flags.BUSY` set;
  its real outcome lands in `STATUS.last_cmd/last_result` once `BUSY` clears;
- any other `BOOT` request is answered `BUSY`, meaning **rejected, resend later**;
- the node may stall the bus (the CPU stops while flash is programmed), so
  host errors during this window mean "not yet". The host waits `t_page_ms`
  between polls.

Retries are safe: a `WRITE` identical to the last accepted chunk is
acknowledged and ignored, and `BEGIN` can always be repeated. A `COMMIT`
retried after it succeeded returns `DENIED`, so the host checks success by
`IDENTIFY` after `RUN` (fw version, no `BOOTLOADER` flag).

Image header (`.ulf` files start with it, followed by the image):

| Off | Field |
|---|---|
| 0 | `magic u32 = 0x31464C55` ("ULF1") |
| 4 | `vendor u16` |
| 6 | `module_type u16` |
| 8 | `hw_rev u8` (`0xFF` = any) |
| 9 | `fw_major u8, fw_minor u8, fw_patch u8` |
| 12 | `size u32` (image bytes) |
| 16 | `crc32 u32` (image) |
| 20 | reserved, 8 bytes, zero |
| 28 | `hdr_crc u32` (CRC-32 of bytes 0–27) |

CRC-32 is IEEE 802.3 (reflected, poly `0xEDB88320`, init/xorout `0xFFFFFFFF`).

`COMMIT` rejects (`BAD_IMAGE`) a header whose `hdr_crc`, `vendor`,
`module_type`, `hw_rev` or `size` don't match, or whose image CRC doesn't match
the flash. **Power-loss safety** comes from `BEGIN` erasing the header first and
`COMMIT` writing it last. Any interruption leaves no valid header, and the node
stays in the bootloader on the next boot.

Boot decision (bootloader, at reset): stay in the bootloader if the RAM entry
key is set (`ENTER_BOOT`), or the header is missing or its `hdr_crc` is bad, or
the app's initial SP or reset vector is outside the valid ranges. Otherwise jump.
The full image CRC is checked at `COMMIT`, not at every boot, to keep boot time
short.

The bootloader answers at the node's persisted address (or a dynamic one), so
several nodes on one chain can be updated without unplugging anything.

### 4.5 `CLOCK`

| cmd | Name | Request payload |
|---|---|---|
| `0x50` | `SET` | `running u8` (0/1), `ppqn u16`, `next_tick u32` |

`next_tick` is the number of the next SYNC edge. From there the node counts edges
by itself, so an LFO, a clock divider or an envelope on the module stays locked to
the song. The host sends it to every SYNC node on start, stop and continue, when the
song position jumps, and to a node that restarted.

`SET` **drops every staged value**, because it belonged to another position. Send
`CLOCK_SET` first and then `STAGE` the values of the next tick.

Edges only happen while the clock runs. To apply something while it is stopped, use
`SET`.

## 5. Host procedures

### Enumeration

```
1. for a in ASSIGNED range:
     IDENTIFY(a)
       NACK      → empty
       PEC ok    → known node (UID → a)
       PEC fail  → RELEASE(a)              # two nodes kept the same address
2. repeat up to 8 rounds:
     EVICT(seed = round, skip list)        # only with a skip list, also once before step 1
     for a in DYNAMIC pool:
       IDENTIFY(a)
         NACK     → empty
         PEC ok   → ASSIGN(uid, next free assigned addr), verify by IDENTIFY there
         PEC fail → REROLL(a, seed = round + 1)
     stop when a round makes no REROLL
3. for every node: LINE(role of this port, or off if the node can't do it)
```

Addresses in the skip list are left out of every step.

A host repeats step 2 on the bulk bus at a slow rate to catch hot-plugged nodes.

### Outputs on a SYNC port: work one tick ahead

```
clock tick N, first of all:      raise SYNC          → every module applies the values of tick N
bus task, right after:           lower SYNC
                                 STAGE the values of tick N + 1, CV first, then gates
                                 then at most one read or one low-priority write (LEDs) at a time
```

- The edge is the only moment that matters, and it doesn't depend on the bus. A
  `STAGE` may arrive at any time between two edges.
- **CV goes before gates.** If the bus is overloaded and a frame arrives late, a gate
  comes one tick late with the right pitch, never on time with the old one.
- Values played live, with no known tick, use `SET` and are applied on arrival.
- A module loads its hardware when the staged value arrives (DAC buffers, shift
  registers) and only fires the trigger (LDAC, RCLK) on the edge.

### Inputs

On an IRQ port, the host runs `EVENT_READ` while IRQ is low, starting with the node
after the last one it read. It never reads nodes without the `IRQ` cap. It stops
when IRQ is released, or after a whole pass without events (a shared line that
another bus holds low).

On a port without IRQ, the host reads each input node every 2 ms with a small batch,
and with full batches as long as they come back full. Between two reads it lets waiting
outputs go first.

Every I²C call uses a finite timeout. About every 100 ms the host reads the `STATUS`
of one node, to learn `OUTPUTS_OFF` and to find nodes that restarted, stopped answering or
received damaged requests. With *n* nodes on the bus it notices within *n* × 100 ms.

### Firmware update

```
IDENTIFY → check vendor/module_type/hw_rev against the .ulf header
if not BOOTLOADER: ENTER_BOOT, wait ~50 ms, find the node again (same addr, else by UID in the dynamic pool)
INFO → BEGIN (poll) → WRITE 64 B chunks (poll when BUSY) → COMMIT (poll) → RUN
locate by UID → IDENTIFY → confirm the new fw version and no BOOTLOADER flag
```

## 6. Versioning

`IDENTIFY.proto` is bumped on any incompatible change. Hosts must refuse nodes
with an unknown major protocol version, except to reflash them.

| proto | Spec | Changes |
|---|---|---|
| 1 | v0.1 | first draft |
| 2 | v0.2 | pin 3 is `SYNC` or `IRQ` and off until `LINE`. `STAGE` + SYNC edge replace `LATCHED` + `LATCH`. `CLOCK_SET` replaces `TRANSPORT` and `TIME`. New: `SET_MASK`, `EVICT`, `OUTPUTS_OFF`, `STATUS.damaged` |
