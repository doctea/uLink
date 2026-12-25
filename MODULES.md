# Module registry

`vendor` and `module_type` are reported by `SYS_IDENTIFY` and checked against
the `.ulf` header before any flash is touched. Ids are never reused.

## Vendors

| vendor | Owner |
|---|---|
| `0x0000` | reserved (invalid) |
| `0x0001` | midilab / uMODULAR |
| `0x0002`–`0x7FFF` | assigned on request (open a PR) |
| `0x8000`–`0xFFFE` | free for private / DIY use, no registration |
| `0xFFFF` | reserved |

## uMODULAR modules (`vendor 0x0001`)

| module_type | Module | Port | Parameters |
|---|---|---|---|
| `0x0010` | `track_strip` — 24 buttons + 24 LEDs | `I2C-B` | `0–23` button `BOOL R NOTIFY` · `32–55` led `U16 W 0–255` |
| `0x0020` | `gate16` — 16 gate outs | `I2C-A` | `0–15` gate `BOOL W` · `16–31` gate length ms `U16 W` · `32` gates `BITS16 W SYNC` (all 16) · `33` fire `TRIGGER W SYNC` (all 16) · LEDs |
| `0x0021` | `cv16` — 16 CV outs (`DAC81416`) | `I2C-A` | `0–15` cv `S16 W SYNC` · `16–31` range `ENUM W` · `32–47` slew `U16 W` · LEDs · per-channel LFO rate/shape (on-bridge) |
| `0x0022` | `cv8gate8` (`DAC81408`) | `I2C-A` | `0–7` cv `S16 W SYNC` · `8–15` gate `BOOL W` · `16–23` range `ENUM W` · `32` gates `BITS16 W SYNC` (all 8) · `33` fire `TRIGGER W SYNC` (all 8) · `40–47` gate length ms `U16 W` · LEDs |

The contracts in [`modules/`](modules/) are the exact version of this table, with a name for
every parameter: `track_strip.h`, `gate16.h`, `cv16.h`, `cv8gate8.h`.

LEDs, on modules with one RGB LED per output: `48–63` led `U16 W` (RGB565) ·
`64` led override `BITS16 W` (bit *i* = LED *i*).

All of them are drafts until the module's firmware lands.

## A new module

One header describes the module for everybody: the brain, the module's firmware, and
whoever writes an app for it.

1. Pick a `vendor` and `module_type` (above; `0x8000`–`0xFFFE` needs no registration).
2. Write its contract, `modules/<name>.h`, or a header in your own project:

   ```c
   #ifndef MY_LFO_H
   #define MY_LFO_H
   #include "../src/ulink.h"

   enum {
   	LFO_RATE = 0,   /* 0..3: 0.01 Hz steps */
   	LFO_OUT = 8,    /* 8..11: signed, waits for SYNC */
   	LFO_KNOB = 16   /* 16..19: position 0..1023 */
   };
   static const ulink_desc_t my_lfo_params[] = {
   	/* first id, count, type, flags, min, max, name (up to 8 letters) */
   	{ LFO_RATE, 4, ULINK_T_U16, ULINK_P_R | ULINK_P_W, 0, 5000, "rate" },
   	{ LFO_OUT, 4, ULINK_T_S16, ULINK_P_R | ULINK_P_W | ULINK_P_SYNC, 0x8000, 0x7FFF, "out" },
   	{ LFO_KNOB, 4, ULINK_T_U16, ULINK_P_R | ULINK_P_NOTIFY | ULINK_P_NOTIFY_ON, 0, 1023, "knob" }
   };
   /* vendor, module_type, parameters, number of groups, then the gate mask or three zeros */
   static const ulink_contract_t LINK_MY_LFO = { 0x8000, 0x0001, my_lfo_params, 3, 0, 0, 0 };
   #endif
   ```

3. Firmware: `beModule(&Wire, PIN3, LINK_MY_LFO)`, or `ulink_node_init()` without Arduino.
4. App: `plug(LINK_MY_LFO)`, then `setParam(LFO, LFO_RATE + 1, 250)`. Nothing else changes in
   the brain or in uLink.

- **Ids keep their meaning.** Later firmware may add parameters, never change or remove
  them. The brain refuses a module that lacks something the contract promises
  (`ULINK_LINK_MISMATCH`), because it needs a firmware update.
- Ids are `0..127`. Values are 16 bits. Keep parameters that change together within
  16 consecutive ids: they travel in one frame.
- **Gates**: the last three numbers of the contract are the id of the `BITS16` mask, the
  first single gate and their count. A write to either form then updates both.
- For a module in `modules/`, also add a line to the table above.

## Which port

| Port | Pin 3 | For |
|---|---|---|
| **I2C-A** | `SYNC` | modules that follow the clock: CV, gates, and later MIDI. Never buttons, knobs or anything a player touches |
| **I2C-B** | `IRQ` | modules that receive user input: buttons, encoders, knobs, touch |

A module in the wrong port still works and can't damage anything, with less exact
timing: inputs are polled on I2C-A, and outputs apply on arrival on I2C-B.

MIDI inputs on I2C-A are polled, because pin 3 is the clock there. A MIDI module
therefore needs a deep input queue (64 messages or more) and a time stamp on each message.

## Rules for output modules

- **Load early, trigger on the edge.** Write the DAC buffers or shift registers when a
  staged value arrives, and only pulse LDAC or RCLK in the SYNC interrupt. Any SPI DAC
  is fine if it can be loaded first and triggered later.
- **Shared SPI and 74HC595.** A 595 has no chip select, so every transfer to another chip
  on the same SPI also shifts through it and destroys gates that were loaded early. Send
  LED data right after an edge and shift the gates **last**. If anything else used the SPI
  since, shift them again before the next edge.
- **Gates** have both forms, single `BOOL`s and one `BITS16` for all of them
  (see the contract of `gate16`). The clock drives the mask. The single ones are for live playing.
  Both are levels: the gate stays as it is until the brain changes it.
- **Timed gates** are fired, not set. *Fire* is a `TRIGGER` with one bit per gate: a 1 starts that
  gate for its *length*, a 0 leaves it alone, and the module ends it by itself. The jack is high
  while the level is on **or** the fired gate runs. Firing a gate that is still running ends it and
  starts it again after a gap of about 1 ms, so the next module sees a new edge. A trigger is sent
  every time and is never repeated after a damaged frame or a restart, so a finished note can't
  come back. The brain sets all the bits of a tick in one call: a second call replaces the first.
- **Live values must not fire waiting ones.** A live CV write may update only its own channel.
  If the DAC can't do that, trigger, and then load the waiting values again.
- **LEDs follow their own output** by default, with no bus traffic: gate on or off, CV
  level and polarity. The brain takes over single LEDs by setting their bit in *led
  override* and writing an RGB565 colour. Gamma and brightness are the module's work.
- **CV unit:** all CV modules use the same one, in volts and independent of the DAC. The
  value is set by the developer of the first CV module and will be written here.
- **CV range** is a per-channel `ENUM`, for modules with more than one range.
- **Calibration** (offset and gain per channel) is stored and applied on the module. The
  brain never sees it.
- **Outputs off:** outputs stay disabled until the bridge and the output supply are both
  up. While they are off, report it with `ulink_node_set_outputs_off()`.
- **Smooth CV** is made on the module: the brain sends a target and a slew time, or LFO
  settings, not a stream of samples.
