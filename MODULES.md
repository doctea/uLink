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

| module_type | Module | Bus | Parameters (draft) |
|---|---|---|---|
| `0x0010` | `track_strip` — 24 buttons + 24 LEDs | `I2C-A` | `0–23` button `BOOL R NOTIFY` · `32–55` led `U16 W 0–255` |
| `0x0020` | `gate16` — 16 gate outs | `I2C-A` | `0–15` gate `BOOL W LATCHED` · `16–31` gate length ms `U16 W` |
| `0x0021` | `cv16` — 16 CV outs (`DAC81416`) | `I2C-A` | `0–15` cv `S16 W LATCHED` · per-channel LFO rate/shape (on-bridge) |
| `0x0022` | `cv8gate8` (`DAC81408`) | `I2C-A` | `0–7` cv `S16 W LATCHED` · `8–15` gate `BOOL W LATCHED` |

Parameter tables are drafts until each module's firmware lands. The node's
`PARAM_DESC` answer is the authority.
