# Leaperkim (Veteran) and Nosfet BLE protocol

Reference for the BLE protocol spoken by Leaperkim "Veteran" electric unicycles and by Nosfet wheels,
which run the same firmware family. Any wheel whose notification stream starts with `DC 5A 5C` speaks
this protocol.

All offsets in this document are **absolute, counted from byte 0 of the reassembled frame** (the `DC`
of the header). Multi-byte fields are big-endian unless stated otherwise.

## 1. Scope and tested hardware

| Wheel | Model id | Firmware | Cells | What was exercised on the project's own hardware |
|---|:---:|---|:---:|---|
| Veteran Lynx | 5 | 5.0.13 | 36S | Telemetry and all extended pages; headlight on/off; max charge voltage write and readback; trip reset |
| Nosfet Aero | 43 | 43.2.54 | 30S | Telemetry and all extended pages; headlight on/off; max charge voltage write and readback |
| Nosfet Xeno | 45 | not recorded | 30S | Telemetry; max charge voltage readback |

Everything else is known only from other sources:

| Source | What it contributes |
|---|---|
| Live capture of the official app talking to a Lynx S (model 9), published by EUC Planet | Beep, tilt-back speed, alarm speed, pedal angle, pedal hardness, PWM limit command frames |
| Official Leaperkim Android app 1.4.1, 1.4.7 and 1.4.8 (static analysis, and FreeWheel's write-up of 1.4.8) | Command set, settings page, lock/password, time sync, SoC tables, model table |
| Nosfet Android app 2.x (static analysis) | Field names, extra page fields, category byte, Nosfet command forms |
| WheelLog and its ports (wheeltalk, EUC Planet) | Frame reassembly, common payload, legacy ASCII commands, older models |
| Vendor firmware images: Lynx 005.0.13, Lynx S 009.0.04, Aero 502.0.07, Xeno 504.0.05 (static analysis) | Command parsing, value tables, acknowledgement, telemetry builder, text commands |

Sherman, Abrams, Sherman S, Patton, Patton S, Sherman L, Oryx, Lynx S, Nosfet Apex and Nosfet Aeon have
not been tested by this project.

## 2. Confidence legend

| Mark | Meaning |
|:---:|---|
| ✅ | Verified on the project's own hardware (section 1) |
| ☑ | Verified by a third-party live capture (including decoders shipped with regression fixtures made from real frames) |
| ◻ | Derived from app decompilation or other open-source code; not live-verified |
| ▣ | Read from the code of a vendor firmware image (Lynx 005.0.13 unless Aero 502.0.07 or Xeno 504.0.05 is named); not live-verified, and other models or versions may differ |
| ❓ | Unknown, or sources disagree |

## 3. Transport

| Item | Value | St. |
|---|---|:---:|
| GATT service | `0000ffe0-0000-1000-8000-00805f9b34fb` | ✅ |
| Characteristic (notify + write) | `0000ffe1-0000-1000-8000-00805f9b34fb` | ✅ |
| Subscription | Write `01 00` to the CCCD (`0x2902`) of `FFE1` | ✅ |
| Handshake / authentication | None. The wheel starts streaming as soon as notifications are enabled | ✅ |
| Write type | Write without response works; it is what the apps prefer | ✅ |
| Notification size | 20 bytes at the default ATT MTU; a frame spans several notifications | ✅ |
| MTU requested by the official Leaperkim app | 120 | ◻ |
| MTU requested by the Nosfet app | 185 | ◻ |
| Command chunking by the official app | At most 20 bytes per write, queued sequentially | ◻ |
| Telemetry watchdog in the official app | No data for 1500 ms means "not receiving" | ◻ |

A larger MTU is optional: the wheel reassembles commands from a byte stream and a client must reassemble
telemetry the same way regardless of MTU.

**Advertised name.** The project's wheels advertise names starting with `LK` (Leaperkim) or `NF` (Nosfet)
followed by digits ✅. The Nosfet app only lists devices whose name starts with `NF` ◻. Names are
user-changeable and older wheels use other patterns ☑, so do not rely on the name alone: the `FFE0`
service is shared with Begode and KingSong, and the reliable discriminator is the first bytes of the
stream (`DC 5A 5C` here, `55 AA` on Begode).

## 4. Incoming frame format

```
 0    1    2    3     4 ...                       LEN   LEN+1 LEN+2 LEN+3
 DC   5A   5C   LEN   payload                     CRC32 (big-endian)        LEN > 38
 DC   5A   5C   LEN   payload ............................................  LEN <= 38, no CRC
```

| Field | Offset | Notes | St. |
|---|---|---|:---:|
| Header | 0..2 | Constant `DC 5A 5C` | ✅ |
| `LEN` | 3 | Number of bytes that follow the length byte. Total frame size is always `LEN + 4` | ✅ |
| Payload | 4.. | Up to `LEN - 1` when a CRC is present, up to `LEN + 3` otherwise | ✅ |
| CRC32 | `LEN`..`LEN + 3` | Present only when `LEN > 38`. Standard CRC-32 (zlib, reflected polynomial `0xEDB88320`) over bytes `0..LEN - 1`, stored big-endian | ✅ for long frames, ☑ for the rule |

Short CRC-less frames are sent by older Sherman / Abrams / Patton-class firmware ☑. Lynx, Aero and Xeno
only send long frames ✅. WheelLog additionally treats every frame as CRC-protected once one valid CRC
has been seen on the connection ☑.

A frame shorter than 36 bytes cannot hold the common payload and must be discarded.

### Reassembly

Notifications are arbitrary slices of a byte stream; frame boundaries do not align with them.

1. Append each notification to a buffer (cap it at a few hundred bytes).
2. Scan for `DC 5A 5C`. Drop everything before it.
3. If the length byte has not arrived yet, wait.
4. Wait until `LEN + 4` bytes starting at the header are available.
5. If `LEN > 38`, verify the CRC.
   - Match: emit the frame and continue scanning right after it.
   - Mismatch: **do not skip `LEN + 4` bytes.** The header may have been a coincidental match inside
     another frame, and its bogus length would swallow real frames. Discard only the first byte of the
     false header and rescan from the next byte.
6. If no bytes arrive for about 100 ms while a frame is incomplete, drop the partial data ☑ (WheelLog).

WheelLog also rejects a candidate frame early when byte `[22] != 0x00`, `[23] & 0xFE != 0` or
`[30]` is not `0x00` / `0x07` ☑. These checks predate the CRC and must not be reused: `[22]` is
non-zero in the frames that follow a command (section 8.2) ▣, so the check throws away exactly the
frames that confirm a write.

## 5. Common payload

Present in every frame.

| Offset | Type | Field | Scale / unit | St. |
|---:|---|---|---|:---:|
| 4 | u16 | Pack voltage | ÷100 → V | ✅ |
| 6 | s16 | Speed | ÷10 → km/h, negative in reverse | ☑ |
| 8 | u32 word-swapped | Trip distance | m | ✅ |
| 12 | u32 word-swapped | Total distance | m | ✅ |
| 16 | s16 | Phase (motor) current | ÷10 → A; positive while braking, by the brake light rule (section 6.7) ▣ | ☑ |
| 18 | s16 | Temperature of the IMU (MPU6050) board | ÷100 → °C. WheelLog calls it MOSFET temperature; the power stage is at live `[59]` | ✅ value, ▣ sensor |
| 20 | u16 | Auto-off timer | s; `900 − idle seconds` on Lynx, `1200 − idle seconds` on Aero ▣, so the full value means the timer is not running. See below | ✅ |
| 22 | u8 | Command acknowledgement countdown, section 8.2; `0x00` otherwise | — | ▣ |
| 23 | u8 | Charging flag | `0x01` = charger connected; only 0 and 1 occur. Set from the level on the charge sense input while the wheel is nearly still, not from current ▣ | ✅ |
| 24 | u16 | Alarm speed | ÷10 → km/h | ☑ |
| 26 | u16 | Tilt-back speed | ÷10 → km/h | ☑ |
| 28 | u16 | Firmware version | See below; `value / 1000` is the model id | ✅ |
| 30 | u8 | High byte of the 24-bit version, see below: `0x00` on Leaperkim, `0x07` on Nosfet | — | ◻ ▣ |
| 31 | u8 | Pedal mode | See below | ❓ |
| 32 | s16 | Pitch angle | ÷100 → °, positive forward | ☑ ▣ |
| 34 | u16 | Motor PWM (duty) | ÷100 → %, a magnitude without sign ▣; valid for model id ≥ 2 | ☑ |

**Word-swapped u32.** Two big-endian u16 words, low word first: for bytes `b0 b1 b2 b3` the value is
`(b2 << 24) | (b3 << 16) | (b0 << 8) | b1` ✅.

**Firmware version.** With `v` = u16 at `[28]`: `major = v / 1000`, `minor = (v / 100) % 10`,
`patch = v % 100`, displayed as `major.minor.patch` (for example `5013` → `5.0.13`) ✅. The official app
builds a 6-digit code from bytes `[30][28][29]` and shows it as `XXX.Y.ZZ` (`005.0.13`) ◻.

**24-bit version.** The vendor apps read `V = [30] << 16 | [28] << 8 | [29]` and print it as six
decimal digits `XXX.Y.ZZ` ◻. `XXX` is the vendor's model code and is the number written inside the
vendor's firmware images (`005.0.13` for Lynx, `502.0.07` for Aero, `504.0.05` for Xeno) ☑.

- Leaperkim: `[30] = 0x00`, so `V` equals the u16 and `XXX` is the model id (`005` = Lynx) ◻ ▣.
- Nosfet: `[30] = 0x07` ◻ ▣. The u16 is only the low 16 bits of `V`, and the familiar Nosfet version is
  an artifact of dropping the high byte: `0x07A8F6` = `502006` = `502.0.06`, while the u16 alone,
  `0xA8F6` = `43254`, reads as `43.2.54`. The same arithmetic maps every Nosfet code onto its model
  id: 501 → 42, 502 → 43, 503 → 44, 504 → 45.

The model id from the u16 stays a valid way to tell models apart, but for Nosfet wheels the version
shown to the user should be the 24-bit one, because it is the one the vendor publishes.

**Pedal mode `[31]`** — sources disagree ❓:

| Source | Reading |
|---|---|
| WheelLog (u16 at `[30]`) | 0 = hard, 1 = medium, 2 = soft |
| Official app | 1 = soft, 2 = medium, 3 = hard; `100 + n` = continuous hardness `n` % on Lynx-class wheels |
| Nosfet app | Pedal hardness, 0–100 % |
| Another open-source client | Nosfet firmware pads this byte with `0x80` |
| Lynx and Xeno firmware ▣ | `100 + pedal hardness in percent`; the three fixed modes are not used |
| Aero firmware ▣ | Constant `0x80` |

**Auto-off timer `[20]`.** On Aero 502.0.07 ▣ the idle counter restarts when the wheel is rocked
(gyroscope rate above a threshold), when the motor turns, while the charger is connected
(`[23]` = 1) and when the headlight button is pressed. No command restarts it. The wheel switches
off when the counter runs out ✅ (Aero 502.0.06).

**Derived values** used by the official app ◻: `battery current ≈ phase current × PWM / 100`,
`power = battery current × voltage`.

### Bytes 36–45 (long frames only)

| Offset | Type | Field | Scale | St. |
|---:|---|---|---|:---:|
| 36 | u8 | Unused: `0x80` on Aero ✅ and Lynx ▣ | — | ▣ |
| 37 | u8 | The official app reads `[36..37]` as one s16 "battery temp mode" ◻. Aero sends the constant `0xC8` ✅; its firmware never writes another value ▣ | — | ▣ |
| 38 | s16 | Battery (bus) current, computed by the controller; not the charge current | ÷10 → A | ◻ ▣ |
| 40..45 | u8 | Unused: `0x80` on Aero ✅ and Lynx ▣ | — | ▣ |

### "Not supported" markers

| Width | Marker | Meaning | St. |
|---|---|---|:---:|
| u8 | `0x80` | The wheel does not implement this field or setting | ✅ |
| s16 | `0x8080` | Same, for two-byte fields | ◻ |

A client must treat these as "no value", not as a number.

## 6. Extended pages

When the frame is longer than 46 bytes, byte `[46]` is a page id. The wheel cycles through the pages by
itself; nothing has to be requested: pages `0x00`–`0x07` in turn, with the settings page in place
of every twentieth frame ▣. Sizes are total frame sizes including header and CRC.

| `[46]` | Page | Size | St. |
|:---:|---|:---:|:---:|
| `0x00`, `0x04` | Live | 77 | ✅ |
| `0x01` | Left battery: cells 1–15 | 87 | ✅ |
| `0x02` | Left battery: cells 16–30 | 87 | ✅ |
| `0x03` | Left battery: temperatures, cells 31+ | 99 on Aero / Xeno, 75 on Lynx ▣ | ✅ 99 |
| `0x05` | Right battery: cells 1–15 | 87 | ✅ |
| `0x06` | Right battery: cells 16–30 | 87 | ✅ |
| `0x07` | Right battery: temperatures, cells 31+ | 99 on Aero / Xeno, 75 on Lynx ▣ | ✅ 99 |
| `0x08` | Settings | 75 on Aero / Xeno, 74 on Lynx ▣ | ✅ 75 |
| `0x20` | Event log, old format; replaces pages `0x00`–`0x07` while a log download runs ▣ | — | ◻ |
| `0x21` | Event log, new format; not sent by Lynx 005.0.13 ▣ | — | ◻ |
| `0x23` | Device name and image URL; not sent by Lynx 005.0.13 ▣ | — | ◻ |

"Left" and "right" are the two battery packs (BMS 1 and BMS 2).

A decoder must take field positions from the offsets below and the end of the data from `LEN`, not
from an expected frame size: the sizes differ between models.

### 6.1 Live — `0x00` / `0x04`

| Offset | Type | Field | Scale | St. |
|---:|---|---|---|:---:|
| 47 | u24 | Wheel uptime | s; increments on Aero | ◻ |
| 50 | u8 | Log index ◻; Aero sends `0xFF` in `[50..54]` ✅ | — | ◻ |
| 55 | u8 | Telemetry rate in tenths of a frame per second (table 0, n = 3); 50 after power-on, which is also the maximum | — | ▣ |
| 56 | u8 | Battery link state ◻; the constant `0x11` on Aero ✅ ▣ | — | ◻ |
| 57 | s16 | Roll angle | ÷100 → ° | ◻ ▣ |
| 59 | s16 | Controller (MOSFET) temperature | ÷100 → °C | ✅ |
| 61 | s16 | Temperature, probably of the CPU chip | ÷100 → °C | ◻ |
| 63 | s16 | Charge current from the wheel's own sensor on the charge input | Probably ÷10 → A, negative while charging ▣ ◻; unconfirmed, see the notes | ❓ |
| 65 | s16 | Peak phase current | ÷10 → A | ◻ |
| 67 | s16 | Pedal angle offset in effect; moves gradually towards the setting | ÷100 → ° | ◻ ▣ |
| 69 | s16 | Left pack current | ÷100 → A | ✅ value, ❓ sign |
| 71 | s16 | Right pack current | ÷100 → A | ✅ value, ❓ sign |

Notes:

- Charge current `[63]`: a raw value between −512 and −257 was seen on Aero while charging. That is
  −51…−26 A at ÷10 and −5.1…−2.6 A at ÷100; the latter matches an ordinary charger. The firmware
  prints the value with one decimal and trips a protection below −250 on Lynx and −150 on Aero ▣,
  which points to ÷10 and does not fit the recorded values. On Aero the value is the ADC reading
  of the charge input minus a stored zero offset, scaled by 242 / 256 and averaged ▣. With no
  charger an Aero reads about 420 ✅, so the zero offset of that wheel is not calibrated and the
  absolute value cannot be trusted.
- Pack currents: the official app displays the absolute value. The wheel forwards the current
  reported by each battery board unchanged ▣ (Aero), so the sign convention is the board's and is
  not documented by any source.
- The official app is described as reading the right pack current from `[69]` on page `0x04` and from
  `[71]` on page `0x00` ◻. On Lynx and Aero both pages carry left at `[69]` and right at `[71]` ✅.
- There is no headlight state on this page; it is in settings `[47]` and in page `0x01` `[49]`.

### 6.2 Battery cells 1–15 — `0x01` (left) / `0x05` (right)

| Offset | Page | Type | Field | Scale | St. |
|---:|:---:|---|---|---|:---:|
| 47 | `0x01` | u16 | Distance since power-on; not cleared by a trip reset, wraps at 65535 ▣ | m | ◻ ▣ |
| 49 | `0x01` | u8 | Headlight state, 0 / 1: the same variable as settings `[47]`, updated more often ▣ | — | ◻ ▣ |
| 47 | `0x05` | u16 | USB port voltage | ÷100 → V | ◻ |
| 49 | `0x05` | u16 | USB port current | mA (app divides by 1000) | ◻ |
| 51 | `0x05` | u8 | Lock state bitfield, see below | — | ◻ |
| 52 | both | u8 | Series cell count of this pack; the official app accepts 2–120 and falls back to 36 | — | ◻ |
| 53 + 2i | both | u16 | Cell `1 + i` voltage, `i = 0..14` | ÷1000 → V | ✅ |

Lynx 005.0.13 sends `0x80` in the cell count, the USB fields and the lock state: it has no lock or
password ▣. Aero and Xeno send the constant 30 as the cell count on both pages ▣. A headlight
switched on by a binary command reads as 3 on Aero and Xeno, here and in settings `[47]` ▣: any
value other than 0 and `0x80` means "on". On Aero the byte is the headlight mode: the button on the wheel
steps it through 1, 2, 3 and back to 0, and both fields follow within a few seconds ✅ (Aero
502.0.06). The modes are 1 = low, 2 = medium, 3 = high (owner's observation). In the firmware ▣ the
lamp duty is 20, 60 or 110 out of 255 at rest and rises with speed above 3 km/h in every mode,
reaching full brightness at roughly 35, 29 and 23 km/h. With the automatic headlight enabled in the
wheel's menu, the wheel switches to mode 3 in the dark and back to 0 in daylight until the button
is used. A binary headlight command accepts only 0 and 1 and selects mode 0 or 3 ▣. Switching the
daytime running lights changes neither field ✅; their flag is not sent in any page and no command
sets it ▣.

Lock state bits (`0x05`, `[51]`) ◻:

| Bit | Meaning |
|:---:|---|
| 0 | Last password operation succeeded |
| 4 | Wheel is locked |
| 5 | Auto-lock enabled |
| 6 | A password is set |
| 7 | Lock feature must be hidden in the UI |

### 6.3 Battery cells 16–30 — `0x02` (left) / `0x06` (right)

| Offset | Page | Type | Field | Scale | St. |
|---:|:---:|---|---|---|:---:|
| 47 | `0x02` | u8 | Side-tilt cut-off angle | ° | ◻ |
| 48 | `0x02` | u8 | High-speed mode; `0x80` on Aero / Xeno ▣ | 0 / 1 | ◻ |
| 49 | `0x02` | u8 | Low-voltage mode; `0x80` on Aero / Xeno ▣ | 0 / 1 | ◻ |
| 50 | `0x02` | u8 | State of charge computed by the wheel, 0–100. Sent by Aero and Xeno; `0x80` = not supported, as on Lynx ▣ | % | ◻ ▣ |
| 53 + 2i | both | u16 | Cell `16 + i` voltage, `i = 0..14` | ÷1000 → V | ✅ |

### 6.4 Temperatures and cells 31+ — `0x03` (left) / `0x07` (right)

| Offset | Type | Field | Scale | St. |
|---:|---|---|---|:---:|
| 47 + 2i | s16 | Temperature sensor `1 + i`, `i = 0..5` | ÷100 → °C | ✅ |
| 59 + 2i | u16 | Cell `31 + i` voltage, `i = 0..5` | ÷1000 → V | ✅ |
| 71 + 2i | u16 | Cell `37 + i` voltage, as far as the frame extends | ÷1000 → V | ◻ |

On Aero the 18 slots after the temperatures are not all cells ▣ ✅ (502.0.06). The battery board
reports 36 cell slots; the frame continues with other fields of the wheel's battery record:

| Slot | Offset | Content | St. |
|---:|---:|---|:---:|
| 31–36 | 59..70 | Cell slots, zero on a 30-cell pack | ✅ |
| 37 | 71 | Highest cell voltage of the pack, mV | ✅ |
| 38 | 73 | Lowest cell voltage of the pack, mV | ✅ |
| 39–40, 45–46 | 75..78, 87..90 | Zero | ✅ |
| 41–42 | 79..82 | 24-bit counter from the battery board, low word first; only grows. Possibly discharged capacity in 0.01 Ah | ❓ |
| 43–44 | 83..86 | Battery board clock, s, low word first | ▣ |
| 47 | 91 | u16 from the battery board, stable (186…193 seen); possibly a cycle count or a board temperature | ❓ |
| 48 | 93 | s16 from the battery board, noisy, opposite signs on the two packs (−13…+20 seen); possibly a small current | ❓ |

The wheel only forwards slots 41–42, 47 and 48; their meaning is defined by the battery board.

A 99-byte frame has room for cells 31–48. The official app reads cells up to number 120 from this page
when the frame is long enough ◻. Slots beyond the pack's cell count are padding.

### 6.5 Settings — `0x08`

One byte per setting. Field `n` is at offset `47 + n`; the same index `n` addresses the setting in a
write command (section 8). `0x80` means the wheel does not support the setting.

| Offset | n | Field | Values | St. |
|---:|---:|---|---|:---:|
| 47 | 0 | Headlight | 0 = off, any other value = on (section 6.2) | ✅ |
| 48 | 1 | Trip reset trigger | reads `0x00` | ◻ |
| 49 | 2 | Ride mode | 1 = soft, 2 = medium, 3 = hard | ◻ |
| 50 | 3 | Pedal hardness | 0–100 % | ◻ |
| 51 | 4 | Pedal angle adjustment | signed, tenths of a degree, −80…+80 | ◻ |
| 52 | 5 | Tilt-back speed | 10–120 km/h, 200 = off | ◻ |
| 53 | 6 | PWM tilt-back limit | 30–100 %, 200 = off | ◻ |
| 54 | 7 | Alarm speed | 10–120 km/h, 200 = off | ◻ |
| 55 | 8 | Display backlight | 0–100 % | ◻ |
| 56 | 9 | Gyroscope calibration state | 0 / 1 / 2 | ◻ |
| 57 | 10 | Transport mode | 0 / 1 | ◻ |
| 58 | 11 | Display unit | 0 = km, 1 = miles | ◻ |
| 59 | 12 | Voltage correction | signed, −15…+15, tenths of a volt | ◻ |
| 60 | 13 | Low-voltage mode, see below (the Nosfet app calls it low-speed mode); always `0x80` on Aero / Xeno ▣ | 0 / 1 | ✅ |
| 61 | 14 | High-speed mode; always `0x80` on Aero / Xeno ▣ | 0 / 1 | ✅ |
| 62 | 15 | Side-tilt cut-off angle | 35–75 ° | ✅ |
| 63 | 16 | Key tone volume | 0–100 % | ◻ |
| 64 | 17 | Max charge voltage, tenths of a volt above the base | 20–66 on Lynx, 8–72 on Lynx S, 5–59 on Aero / Xeno ▣ | ✅ |
| 65 | 18 | Charge voltage base | V; see below | ◻ ▣ |
| 66 | 19 | Acceleration assist | 0–100 % | ✅ value |
| 67 | 20 | Reserved; `0x80` on Aero ✅ | — | ◻ |
| 68 | 21 | "Accelerometer reduction" in the official app; "Sprint Intensity" in the Nosfet app, whose internal name for it is "crazy level" ◻. In the Aero firmware it scales down how strongly the accelerometer corrects the tilt estimate (attitude filter gains 0.5 → 0.3 and 3·10⁻⁶ → 1.6·10⁻⁶ over 0–100) ▣. Changes how the wheel rides | 0–100 | ▣ |
| 69 | 22 | Over-voltage alert (Nosfet app) / brake pressure alarm (official app); `0x80` on Aero ✅ | 80–125 % | ❓ name |
| 70 | 23 | Reserved; `0x80` on Aero ✅ | — | ◻ |

**Low-voltage mode** (field 13) is a "limp home" mode: the wheel lets the battery discharge
somewhat deeper than usual and sounds its low-battery warnings much less often ✅ (owner's
experience on Lynx).

`charge limit [V] = base + [64] / 10`. The byte at `[64]` is the same byte that the charge-limit command
writes. `[63]` is unrelated to voltage.

Charge voltage base `[65]`: the official app reads this byte as the base and takes 145 when it is
`0x80` ◻. The Lynx 005.0.13 firmware sends `0x80` there and keeps 145 as a constant inside its
own calculation ▣, while this project recorded 145 on Lynx ❓. Lynx S 009.0.04 sends the
constant 145 ▣. The Aero 502.0.07 and
Xeno 504.0.05 images send the constant 121 ▣. A client takes the byte when it is a plausible
voltage and the model table (section 7) when it is `0x00` or `0x80`; both readings then give the
same base.

For fields 5–7 the Nosfet app states that a value above the allowed range is replaced by the maximum
and switches the function off ◻.

The official app calls field 12 a voltage adjustment and shows it as −1.5…+1.5 with a percent
sign ◻; the Nosfet app labels it as a correction that aligns the controller's voltage reading with
the real pack voltage ◻.

### 6.6 Other pages

| Page | Content | St. |
|:---:|---|:---:|
| `0x20` | Event log, old format, three entries per frame | ◻ |
| `0x21` | Event log entry: log number = `[47] << 4 \| [48] >> 4`; index = `([48] & 0x0F) << 8 \| [49]` (4095 = end); `[50]` u32 timestamp; `[54]` u16 event code; `[56]` parameter count (≤ 8); then s32 parameters and a zero-terminated string | ◻ |
| `0x23` | Text: device name, voltage class and image URL as comma-separated quoted strings (GBK encoding in the official app) | ◻ |

### 6.7 Lights on Lynx

Read from the Lynx 005.0.13 firmware ▣.

- **Headlight.** Settings `[47]` and page `0x01` `[49]` report the variable that drives the lamp;
  the button on the wheel changes it too.
- **Rear light strip.** Neither its on/off setting nor the brake light is reported. It is switched
  by the button on the wheel and by table 0, n = 7.
- **Brake light.** The strip goes to full brightness while phase current `[16]` is above +20.0 A
  and speed is above 2.0 km/h for about 0.2 s, and returns as soon as either condition ends. Both
  values are in every frame, so a client can compute the state: raw `[16] > 200` and
  `|[6]| > 20`, held for 0.2 s. That is an estimate, not a reading: it does not know whether the
  strip is enabled, and the sign of the current under braking has not been checked on a wheel.

## 7. Models and per-model constants

`model id = u16 at [28] / 1000`.

| Model id | Wheel | Cells | Full voltage | Charge base | St. |
|:---:|---|:---:|---:|---:|:---:|
| 0, 1 | Sherman (and Sherman Max) | 24 | 100.8 V | ❓ | ☑ |
| 2 | Abrams | 24 | 100.8 V | ❓ | ☑ |
| 3 | Sherman S | 24 | 100.8 V | ❓ | ☑ |
| 4 | Patton | 30 | 126.0 V | ❓ | ☑ |
| 5 | Lynx | 36 | 151.2 V | 145 | ✅ |
| 6 | Sherman L | 36 | 151.2 V | 145 by default | ◻ |
| 7 | Patton S | 30 | 126.0 V | ❓ | ◻ |
| 8 | Oryx | 42 | 176.4 V | ❓ | ◻ |
| 9 | Lynx S | 36 | 151.2 V | 145 | ☑ model, ▣ base |
| 42 | Nosfet Apex | 36 | 151.2 V | ❓ | ◻ |
| 43 | Nosfet Aero | 30 | 126.0 V | 121 | ✅ |
| 44 | Nosfet Aeon | 36 | 151.2 V | ❓ | ◻ |
| 45 | Nosfet Xeno | 30 | 126.0 V | 121 | ✅ |

- Full voltage is `cells × 4.2 V`.
- The series cell count is also on the wire: byte `[52]` of pages `0x01` / `0x05` ◻. Prefer it over
  the table when present; Lynx sends `0x80` there ▣.
- Charge limit range ▣: 147.0–151.6 V on Lynx, 145.8–152.2 V on Lynx S, 121.5–126.9 V on Aero and Xeno (section 8.2).
- Nosfet's own model codes are 501 → Apex, 502 → Aero, 503 → Aeon, 504 → Xeno: the first three
  digits of the 24-bit version (section 5) ☑ for Aero and Xeno, ◻ for the other two.

| Capability | Condition | St. |
|---|---|:---:|
| PWM at `[34]` is valid | model id ≥ 2 | ☑ |
| Binary `LkAp` / `LdAp` commands | model id ≥ 3 (headlight, ride mode, trip reset: any) | ◻ |
| Extended pages | Frame longer than 46 bytes; model id ≥ 5 in practice, some Patton firmware too | ✅ Lynx / Aero / Xeno |
| Official app sends only the `LkAp` half of paired commands | Version code starts with `004` (Patton) | ◻ |

## 8. Outgoing commands

Commands are written to `FFE1`. The wheel reassembles them from the byte stream, so one command may be
split across writes, and the two frames of a pair may share a write.

### 8.1 Frame layout

```
LkAp (legacy):  4C 6B 41 70 | LEN | CMD | 80 80 ... | value | CRC32
LdAp (current): 4C 64 41 70 | LEN | CMD | CAT | 80 80 ... | value | CRC32
```

| Byte | Field | Notes | St. |
|---:|---|---|:---:|
| 0..3 | Magic | ASCII `LkAp` or `LdAp` | ✅ |
| 4 | `LEN` | Total frame length including the 4 CRC bytes. Often called the "opcode", because each setting has its own frame length. The wheel uses it to find the CRC, so a wrong length fails the CRC check; a length above 137 is rejected ▣ | ✅ |
| 5 | `CMD` | Confirmation sound, not an operation: 1–119 makes the wheel beep (tens = duration, units = volume); `0x00` and `0x78` and above, including `0x80`, are silent. It has no effect on what is written ▣. Apps send `0x01`, `0x00`, `0x10` or `0x80` | ✅ as sent, ▣ meaning |
| 6 | `CAT` | Selects the value table for `LdAp`, section 8.2 ▣. `LkAp` frames always use table 0, whatever this byte holds | ✅ as sent, ▣ meaning |
| 7 + n | Data | Value index `n`. `0x80` is outside the accepted range of every setting and means "leave unchanged", so one frame may change several settings ▣; apps set one value and pad the rest | ✅ |
| last 4 | CRC32 | zlib CRC-32 over all preceding bytes, big-endian | ✅ |

Therefore `LEN = n + 12` and the value sits at absolute byte `LEN - 5`.

**Paired sending.** For many commands the official app sends the `LkAp` frame immediately followed by
the `LdAp` frame ◻. What each firmware does with the pair ▣:

| Firmware | `LkAp` frame | `LdAp` frame |
|---|---|---|
| Lynx 005.0.13 | Acted on, through table 0. The 7-byte trip-reset form is rejected: its length byte does not match its size | Acted on |
| Aero 502.0.07 | Parsed, but only n = 8 (event log) is used | Acted on |
| Xeno 504.0.05 | Not recognised | Acted on |

So the `LdAp` frame alone works on all three, and a pair makes Lynx act twice: harmless for the
headlight, but a beep may start again and the confirmation sound of byte 5 plays for each frame.
A client sends only the `LdAp` frame to these wheels. Older firmware is different: the official app
sends only the `LkAp` half to Patton ◻.

**Sound only.** A frame whose data bytes are all `0x80` changes nothing and still plays the
confirmation sound of byte 5 ▣, so a series of such frames makes a rhythm of beeps of one pitch
✅ (Aero 502.0.06). Frames 250 ms apart do not keep a steady rhythm; 350 ms is the shortest step in
use. How the volume digit relates to the volume settings is unknown ❓.

**Padding.** Unused data bytes must be `0x80`, never `0x00`: on Aero and Xeno, table 0 accepts
values 0–9 for pedal hardness (n = 0) and stores them as −10…−1 % ▣.

### 8.2 Value tables and acknowledgement

Byte 6 of an `LdAp` frame selects the table that the value index `n` refers to ▣. This is why one
frame length carries unrelated functions: headlight and trip reset are both `LEN 0x0D`, in
different tables. The tables below are those of Lynx 005.0.13, with the Aero / Xeno differences
listed after them; the Nosfet app names the same categories 0, 2 ("advanced parameters") and 5
("set device time") ◻.

| Byte 6 | Table | St. |
|:---:|---|:---:|
| `0x00`, `0x01` | Table 0, shared with every `LkAp` frame. `0x01` in byte 6 itself resets the trip. On Aero / Xeno `0x01` does nothing | ▣ |
| `0x02` | Table 2: the settings page, index `n` is the field at settings offset `47 + n` | ▣ |
| `0x05` | Clock, section 8.5 | ▣ |
| `0x44` | Factory service actions. **Never send** (section 11) | ▣ |

Table 0 ▣:

| n | Function | Accepted values |
|---:|---|---|
| 0 | Pedal hardness | 10–110, stored as `value − 10`; the fixed modes 1 / 2 / 3 are ignored by Lynx |
| 1 | Headlight | 0 / 1 |
| 2 | Beep | 1 |
| 3 | Telemetry rate, readable at live `[55]` | 1–50 |
| 4 | Pedal angle | −80…+80 |
| 5 | Alarm speed | 10–120, above 100 = off |
| 6 | Stored, never read | 0–2 |
| 7 | Rear light strip, brake light included (section 6.7) | 0 / 1 |
| 8 | Event log: 1 starts the download as pages `0x20`; 2–80 print it as text | |
| 9 | Power off in 10 s | 1 |
| 10 | Side-tilt cut-off angle | 35–75 |

Table 2 ▣ — index and meaning as in section 6.5, with these accepted values:

| n | Setting | Accepted values |
|---:|---|---|
| 0 | Headlight | 0 / 1 |
| 1 | Trip reset | 1 |
| 3 | Pedal hardness | 0–100 |
| 4 | Pedal angle | −80…+80 |
| 5 | Tilt-back speed | 10–120, above 100 = off |
| 6 | PWM limit | 30–100, above 90 = off |
| 7 | Alarm speed | 10–120, above 100 = off |
| 8 | Display backlight | 0–100, step 5 |
| 9 | Gyroscope calibration, two steps. **Never send** (section 11) | |
| 10 | Transport mode | 0 / 1 |
| 11 | Display unit | 0 / 1 |
| 12 | Voltage correction | −15…+15 |
| 13 | Low-voltage mode | 0 / 1 |
| 14 | High-speed mode | 0 / 1 |
| 15 | Side-tilt cut-off angle | 35–75 |
| 16 | Key tone volume | 0–100 |
| 17 | Max charge voltage | 0–70, see below |
| 19 | Acceleration assist | 0–100 |

Indexes 2, 18 and 20 and above are not handled by Lynx 005.0.13 ▣.

Aero 502.0.07 and Xeno 504.0.05 differ from these tables as follows ▣:

- Trip reset exists only as table 2, n = 1.
- PWM limit accepts 30–120, above 95 = off.
- n = 13 and n = 14 are accepted but cannot be read back.
- n = 21 accepts 0–100 and reads back at settings `[68]`.
- Table `0x44` has a different layout; its bytes are not interchangeable with Lynx.

Lynx S 009.0.04 differs from the Lynx tables as follows ▣:

- The image has no `LkAp` marker: only `LdAp` frames are recognised.
- Table 0 has no n = 6 and no n = 7 (rear light strip). Byte 6 values `0x01` and `0x09` do nothing,
  so trip reset exists only as table 2, n = 1.
- Table 0, n = 0 accepts 0–9 and stores them as pedal hardness −10…−1 %, as on Aero and Xeno:
  padding must be `0x80`.
- PWM limit accepts 30–100, above 95 = off.
- A headlight switched on by a command reads as 2, in settings `[47]` and on page `0x01` `[49]`.
- n = 17 accepts 0–120 and clamps the result to 145.80–152.28 V.
- n = 21 accepts 0–100 and reads back at settings `[68]`; n = 22 is not handled and `[69]` is `0x80`.
- The clock frame carries the lock and password fields (section 8.5), and the lock state is sent
  on page `0x05` `[51]`.
- Page `0x02` `[50]` carries the state of charge computed by the wheel.
- Page `0x23` is a text record with the model name, system voltage and picture address.
- The confirmation sound of byte 5 lasts `50 × tens` units (25 when the tens digit is 0) at volume
  `100 × units` on a scale of about 1000.

**Charge limit** ▣: the wheel adds `value / 10` to its base and then limits the result.

| Firmware | Base | Accepted values | Result limited to | Effective values |
|---|---:|---|---|---|
| Lynx 005.0.13 | 145 V | 0–70; 71 and above are skipped | 147.0–151.6 V | 20–66 |
| Lynx S 009.0.04 | 145 V | 0–120; above are skipped | 145.80–152.28 V | 8–72 |
| Aero 502.0.07, Xeno 504.0.05 | 121 V | 0–120; above are skipped | 121.5–126.9 V | 5–59 |

A skipped value leaves the setting unchanged and gives no error.

**Acknowledgement** ▣. A frame with a valid CRC sets a counter to 3. The next telemetry frame has
`[22] = 2` and is normally the settings page, sent out of turn; the following frames have
`[22] = 1` and then `0`. Aero and Xeno count the same way but send the settings page in the frame
with `[22] = 1`. This confirms that the frame was received, not that the value was
accepted: a value outside the accepted range is skipped silently. Acceptance is confirmed only by
the readback field.

### 8.3 Command table

"Pair" = `LkAp` frame followed by `LdAp` frame. Value byte = absolute offset of the value.
The official app sends a pair as one write of both frames, and only the `LkAp` half when the
version starts with `004` (Patton). Its version 1.4.1 has no `LdAp` forms of the table 0
commands and sends the `LkAp` frame alone ◻.

| `LEN` | `CMD` | `CAT` | n | Value byte | Function | Value range | Form | St. |
|:---:|:---:|:---:|---:|---:|---|---|---|:---:|
| `0x0C` | `01` | `00` | 0 | 7 | Ride mode | 1 = soft, 2 = medium, 3 = hard | Pair | ◻ |
| `0x0D` | `01` | `00` | 1 | 8 | Headlight | 0 / 1 | Pair | ✅ Lynx, Aero |
| `0x0D` | `00` | `02` | 1 | 8 | Trip reset | 1 | Pair; the `LkAp` half is 7 bytes with the value at byte 6 | ✅ Lynx |
| `0x0E` | `00` | `00` | 2 | 9 | Beep | 1 | Pair; `LdAp` half required | ☑ Lynx S |
| `0x0F` | `01` | `02` | 3 | 10 | Pedal hardness | 0–100 | `LdAp` | ☑ Lynx S |
| `0x10` | `01` | `00` | 4 | 11 | Pedal angle adjustment | signed tenths of a degree, −80…+80 | Pair | ☑ Lynx S `LkAp` half, ◻ pair |
| `0x11` | `01` | `00` | 5 | 12 | Alarm speed | km/h | Pair | ☑ Lynx S `LkAp` half, ◻ pair |
| `0x11` | `01` | `02` | 5 | 12 | Tilt-back speed | km/h | `LdAp` | ☑ Lynx S |
| `0x12` | `01` | `02` | 6 | 13 | PWM tilt-back limit | 30–100 % | `LdAp` | ☑ Lynx S |
| `0x14` | `01` | `02` | 8 | 15 | Display backlight | 0–100 % | `LdAp` | ◻ |
| `0x14` | `01` | `00` | 8 | 15 | Start event-log download | 1 | `LdAp` | ◻ ▣ |
| `0x15` | `01` | `02` | 9 | 16 | Gyroscope calibration — **never send** (section 11) | — | — | ◻ |
| `0x16` | `01` | `00` | 9 | 16 | Power off in 10 s | 1, followed by one `0x80` | Pair | ◻ experimental |
| `0x16` | `01` | `00` | 10 | 17 | Side-tilt cut-off angle | 35–75 ° | Pair | ◻ |
| `0x16` | `01` | `02` | 10 | 17 | Transport mode | 0 / 1 | `LdAp` | ◻ |
| `0x17` | `01` | `02` | 11 | 18 | Display unit | 0 = km, 1 = miles | `LdAp` | ◻ |
| `0x18` | `01` | `02` | 12 | 19 | Voltage correction | signed, −15…+15 | `LdAp` | ◻ |
| `0x19` | `01` | `02` | 13 | 20 | Low-voltage mode | 0 / 1 | `LdAp` | ◻ |
| `0x1A` | `01` | `02` | 14 | 21 | High-speed mode | 0 / 1 | `LdAp` | ◻ |
| `0x1C` | `01` | `02` | 16 | 23 | Key tone volume | 0–100 % | `LdAp` | ◻ |
| `0x1D` | `01` | `02` | 17 | 24 | Max charge voltage | `(V − base) × 10`, range per model (section 8.2) | `LdAp` only | ✅ Lynx, Aero |
| `0x1F` | `01` | `02` | 19 | 26 | Acceleration assist | 0–100 % | `LdAp` | ◻ |
| `0x21` | `01` | `02` | 21 | 28 | Sprint intensity / acceleration reduction | 0–100 % | `LdAp` | ◻ |
| `0x22` | `01` | `02` | 22 | 29 | Over-voltage alert / brake pressure alarm | 80–125 % | `LdAp` | ◻ |
| `0x12` | `00` | `05` | — | 7..13 | Time sync | see 8.5 | `LdAp` | ◻ |
| `0x19` | `00` | `05` | — | 7..20 | Lock / password | see 8.5 | `LdAp` | ◻ experimental |

The value is sent as shown on the app's slider: the wire carries the real value (km/h, %, degrees × 10),
without the UI offsets that appear in some app-derived tables ☑.

FreeWheel reports that it sends `LEN 0x1E` (n = 18) as "brake pressure alarm" on Nosfet wheels. On
Leaperkim wheels n = 18 is the position of the charge voltage base; Lynx 005.0.13 does not handle
a write to it ▣, other firmware may. Do not send this frame (section 11).

### 8.4 Ready-to-send examples

CRCs computed with zlib CRC-32 and checked against published frames.

| Command | Bytes | St. |
|---|---|:---:|
| Headlight on | `4C 6B 41 70 0D 01 80 80 01 57 ED 3B D5` + `4C 64 41 70 0D 01 00 80 01 6F F8 32 F9` | ✅ |
| Headlight off | `4C 6B 41 70 0D 01 80 80 00 20 EA 0B 43` + `4C 64 41 70 0D 01 00 80 00 18 FF 02 6F` | ✅ |
| Trip reset | `4C 6B 41 70 0D 00 01 0D 87 4D 4A` + `4C 64 41 70 0D 00 02 80 01 D4 C0 81 F2`; the second frame does the work ▣ | ✅ |
| Beep | `4C 6B 41 70 0E 00 80 80 80 01 CA 87 E6 6F` + `4C 64 41 70 0E 00 00 80 80 01 F8 67 9F 85` | ☑ |
| Charge limit, value 20 | `4C 64 41 70 1D 01 02 80 80 80 80 80 80 80 80 80 80 80 80 80 80 80 80 80 14 58 9D FC 0E` | ✅ |
| Charge limit, value 62 | `4C 64 41 70 1D 01 02 80 80 80 80 80 80 80 80 80 80 80 80 80 80 80 80 80 3E 83 26 35 D8` | ✅ |

Charge limit value: `round((V − base) × 10)`, kept inside the range the model accepts (section 7).

| Wheel | Base | Target | Value | Readback |
|---|---:|---:|---:|---|
| Lynx | 145 | 147.0 V | 20 | 147.0 V ✅ |
| Lynx | 145 | 151.2 V | 62 | 151.2 V ✅ |
| Aero | 121 | 123.0 V | 20 | 123.0 V ✅ |
| Aero | 121 | 122.0 V | 10 | 122.0 V ✅ |

Trip reset zeroes the trip distance and leaves the total distance untouched ✅ (Lynx 5.0.13). The
headlight state reads back in settings `[47]` ✅.

```python
import struct, zlib

def frame(body: bytes) -> bytes:
    return body + struct.pack(">I", zlib.crc32(body))

def ldap_setting(n: int, value: int, cat: int = 0x02, cmd: int = 0x01) -> bytes:
    body = bytes([0x4C, 0x64, 0x41, 0x70, n + 12, cmd, cat]) + b"\x80" * n + bytes([value & 0xFF])
    return frame(body)

assert ldap_setting(17, 20).hex(" ").endswith("14 58 9d fc 0e")
```

### 8.5 Structured commands (category 5)

| Command | Layout | St. |
|---|---|:---:|
| Time sync | `4C 64 41 70 12 00 05` · year − 2000 · month · day · hour · minute · second · time zone in whole hours · CRC32 | ✅ Aero |
| Lock / password | `4C 64 41 70 19 00 05` · the same 7 time bytes · current password (u24) · action · new password (u24) · CRC32 | ◻ |

Password: a 6-digit decimal number stored as a big-endian u24. Actions: 0 = unlock, 1 = lock,
2 = disable auto-lock, 3 = enable auto-lock, 11 = set / change / clear the password. The result is
reported in the lock state byte (section 6.2).

The official app sends the time sync once per connection when the first telemetry arrives, and repeats
it 2 s later ◻. The wheel uses the clock to timestamp its event log. Telemetry does not depend on it ✅.

The fields are local time; the wheel keeps Unix time in UTC and subtracts the zone ✅. Aero 502.0.06
applies a single frame at once and records a `SetTime` event with the fields it received ✅. Its
clock had gained 110 s in 78 days.

The controller has no clock of its own while switched off: at power-on it takes the last stored
time and adds the seconds counted meanwhile by the battery board ▣ (Aero).

Lynx 005.0.13 applies the time when the left battery has reported its own clock and the two differ
by more than an hour; otherwise only every tenth time sync takes effect. It does not read the bytes
after the time zone: there is no lock or password in this firmware ▣.

### 8.6 Legacy ASCII commands

Plain ASCII written to `FFE1`, no framing and no CRC. The official app switches to them when it sees
two consecutive frames shorter than 47 bytes ◻.

| ASCII | Function | St. |
|---|---|:---:|
| `b` | Beep (model id < 3) | ☑ |
| `SetLightON` / `SetLightOFF` | Headlight; on Lynx the same lamp as the binary command ▣ | ☑ old models, ▣ Lynx |
| `SETs` / `SETm` / `SETh` | Pedals soft / medium / hard | ☑ old models |
| `CLEARMETER` | Trip reset. The official app sends it only in the ASCII mode described above, and the binary pair otherwise ◻. This project saw Lynx 5.0.13 ignore it, yet its firmware has the handler and it calls the same function as the binary command ▣ | ☑ old models, ❓ Lynx |
| `AT+RINTOPRO` | Reboots into the firmware-update bootloader. **Never send** (section 11) | ◻ ▣ |
| `AT+RSYSRST` | Reboots the controller. **Never send** | ▣ |
| `AT+RINTOCALMODE`, `AT+MotoCOffst` | Gyroscope and motor current sensor calibration. **Never send** | ▣ |
| `lfsFileOpt(…)`, `OLDCMD` | File system access and control-loop tuning. **Never send** | ▣ |
| `SetFluxWOn` / `SetFluxWOff`, `UseHall`, `U0Slow2500` / `U0Slow11000`, `AT+RSYSRSTs` | Aero / Xeno only; motor control and reboot by their names. **Never send** | ▣ |
| `CHANGESTRORPACK` | Switches the wheel from binary telemetry to debug text. **Never send**: clients stop receiving data, and the way back passes through a service mode that can break the Bluetooth link | ▣ |

One client treats the ASCII light command and the binary headlight frame as two separate lamps (low and
high beam) ❓. On Lynx and Aero the binary frame switches the headlight reported in settings `[47]` ✅,
and in the Lynx firmware both commands, the button on the wheel and the lamp output share one
variable ▣.

## 9. Nosfet differences

| Topic | Nosfet | St. |
|---|---|:---:|
| Model ids | 42 Apex, 43 Aero, 44 Aeon, 45 Xeno | ✅ 43, 45 |
| Frames, pages, CRC | Identical to Leaperkim | ✅ Aero |
| Advertised name | Starts with `NF`; the app filters on it | ✅ / ◻ |
| MTU request by the app | 185 | ◻ |
| Charge voltage base | 121 on Aero and Xeno | ✅ |
| Headlight and charge-limit commands | Leaperkim frames from section 8.4 work unchanged | ✅ Aero |
| Settings write by the Nosfet app | One `LdAp` frame of fixed length: `LEN 0x23`, `CMD 0x10`, `CAT 0x02`, 24 data bytes, field `n` set and the rest `0x80`; no `LkAp` frame | ◻ |
| Time sync by the Nosfet app | `LEN 0x23`, `CMD 0x80`, `CAT 0x05`, same 7 time bytes (time zone −12…+12) | ◻ |
| Event log start / stop | `LEN 0x1E`, `CMD 0x80`, `CAT 0x00`, data index 8 = `0x01` / `0xFF` | ◻ |
| "Enter screen" sound | `LEN 0x23`, `CMD 0x10` or `0x00`, `CAT 0x02`, no data | ◻ |
| Gyroscope calibration | A two-step sequence through settings field 9; the first step already switches the motor off. Never send (section 11) | ◻ |
| Firmware update | The app enters the bootloader with ASCII `AT+RINTOPRO`. Never send (section 11) | ◻ |

Disputed on Nosfet ❓:

| Item | Reading A | Reading B |
|---|---|---|
| Settings `[65]` | Nosfet app and official app: charge voltage base, with raw `0x80` taken as 145 V; the Aero and Xeno images send the constant 121 ▣ | FreeWheel: brake pressure alarm; the official app reads that alarm at `[69]` |
| Settings `[69]` | Nosfet app: over-voltage alert, 80–125 % | FreeWheel (Leaperkim): brake pressure alarm, 80–125 % |
| Common `[31]` | Nosfet app: pedal hardness 0–100 % | Another client: `0x80` padding on Nosfet firmware |
| `CMD` byte | Nosfet app writes settings with `0x10` | Leaperkim frames with `0x01` are accepted by Aero ✅; on Lynx the byte only selects the confirmation sound ▣ |

Until `[65]` has been read from a live Aero / Xeno settings page, take the base from the model table
(121) when `[65]` is `0x00` or `0x80`, and do not use the 145 V fallback on 30S wheels.

## 10. State of charge

| Method | Empty | Full | Notes | St. |
|---|---:|---:|---|:---:|
| Wheel-reported | — | — | Page `0x02`, `[50]`, 0–100. The official app uses it instead of its tables when valid. Aero computes it linearly from the smoothed voltage, 94.50 V = 0 % and 123.90 V = 100 % ▣; Lynx does not send it ▣ | ◻ ▣ |
| Factory curve | 3.150 V/cell | 4.125 V/cell | 100-point tables in the official app, one per voltage class; non-linear | ◻ |
| Naive linear | 3.000 V/cell | 4.200 V/cell | Simple, but reads high across the range, most at the bottom | — |
| WheelLog | 3.306 V/cell | 4.113 V/cell | Linear per family (for example `(V×100 − 11902) / 29.03` for 36S), plus an optional non-linear variant | ☑ |

Factory table endpoints:

| Class | Cells | 0 % | 100 % |
|---|:---:|---:|---:|
| 100.8 V | 24 | 75.60 V | 99.00 V |
| 126.0 V | 30 | 94.50 V | 123.75 V |
| 151.2 V | 36 | 113.40 V | 148.50 V |

The official app's fallback for 24S wheels is piecewise linear. Expressed per cell it approximates the
tables for every class ◻:

| V/cell | 3.150 | 3.333 | 3.467 | 3.571 | 3.675 | 3.770 | 3.890 | 4.025 | 4.167 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| SoC % | 0 | 13 | 25 | 38 | 50 | 63 | 75 | 87 | 100 |

The fallback reaches 100 % at 4.167 V/cell while the tables reach it at 4.125 V/cell: the app
uses the fallback only for a hardware version missing from its model table ◻.

Naive versus factory on a 36S pack:

| Pack voltage | V/cell | Naive linear | Factory |
|---:|---:|---:|---:|
| 113.4 V | 3.150 | 12.5 % | 0 % |
| 120.0 V | 3.333 | 27.8 % | 12 % |
| 130.0 V | 3.611 | 50.9 % | 42 % |
| 140.0 V | 3.889 | 74.1 % | 74 % |
| 148.5 V | 4.125 | 93.8 % | 100 % |

Recommended order: wheel-reported value when it is 0–100, otherwise the factory curve scaled by the
cell count. Voltage sags under load, so any voltage-based figure is only stable at rest.

## 11. Safety

A wheel that receives a wrong command while someone is riding it can cause a fall. A bridge that is
permanently connected must be conservative.

### Never send, never expose

| Command | Why |
|---|---|
| ASCII `AT+RINTOPRO` | Puts the controller into the firmware-update bootloader. The wheel stops working as a vehicle until a firmware image is delivered. Some app-derived notes describe it as a harmless "info mode"; it is not |
| Every other ASCII command marked "never send" in section 8.6 | Reboot, calibration, file system access, control-loop tuning, loss of telemetry |
| Any `LdAp` frame with byte 6 = `0x44` | Factory service table, with a different layout on Lynx and on Aero / Xeno: erases the event log, and replaces the total distance with a start value that cannot be undone ▣. One wrong byte 6 is enough |
| Gyroscope calibration (`LEN 0x15`, or settings field 9) | Switches the motor off and rewrites the level reference. A rider on the wheel falls; a wrong reference makes the wheel unrideable |
| Any frame with value index 18 (`LEN 0x1E`) | Overwrites the charge voltage base on Leaperkim wheels; meaning on Nosfet is disputed |
| Frames with unknown `LEN` / `CAT` / index combinations, and fuzzing of any kind | The value tables are only partly known, and power off and calibration differ from harmless settings by one byte |
| Firmware-update traffic | Out of scope for a telemetry bridge. The official app streams the image as raw bytes with no framing, acknowledgement or checksum of its own ◻, so nothing on the client side protects an interrupted or wrong transfer |

### Experimental — app-derived only, keep disabled by default

| Command | Risk |
|---|---|
| Power off (`LEN 0x16`, value at byte 16) | Shuts the wheel down after about 10 s. Fatal while riding. Shares its frame length with side-tilt angle and transport mode |
| Lock / password (`LEN 0x19`, `CAT 0x05`) | A wrong layout or a lost password can leave the wheel locked |
| Transport mode | Prevents the wheel from starting |
| Ride-affecting settings: pedal hardness and angle, tilt-back and alarm speed, PWM limit, side-tilt angle, high-speed and low-voltage mode, acceleration assist, sprint intensity, voltage correction | Change how the wheel behaves under the rider. Offer them only when the wheel is stationary, and never automate them |

### Considered safe

| Command | Conditions |
|---|---|
| Headlight, beep | — |
| Trip reset | Only the trip counter is cleared |
| Max charge voltage | Keep the value inside the range of the model and compute it from the correct base. A wrong base shifts the limit by 24 V |
| Time sync | Affects log timestamps only; not verified by this project |

General rules: always append a correct CRC; reject out-of-range values before building a frame; send
nothing while the model id is unknown; after a write, confirm through the readback field instead of
assuming success.

## 12. Open questions

To be checked on real wheels (Lynx, Aero and Xeno are available to the project).

Telemetry:

- [ ] Settings `[65]` on Aero and Xeno: 121, `0x80`, `0x00`, or something that changes with the brake alarm setting?
- [ ] Settings `[65]` on Lynx: 145 as recorded, or `0x80` as its firmware says? Frame sizes of pages `0x03` / `0x07` / `0x08` on Lynx: 75 / 75 / 74?
- [ ] Common `[22]` after a command: 2, then 1, then 0, with the settings page sent out of turn?
- [ ] Common `[30]`: `0x00` on Lynx and `0x07` on Aero / Xeno, as derived?
- [ ] Common `[31]`: value on Aero and Xeno while changing pedal hardness.
- [ ] Page `0x01` `[49]`: does it follow the headlight, including the button on the wheel, on all three wheels?
- [ ] Brake light estimate (section 6.7): record telemetry and film the rear light on a ride.
- [ ] Live `[63]` charge current: scale (÷10 or ÷100) and sign against the charger's own reading.
- [ ] Live `[69]` / `[71]`: sign while charging and while riding; do the two sum to battery current `[38]`?
- [ ] Battery current `[38]`, chip temperature `[61]`, peak phase current `[65]`: plausibility on all three wheels.
- [ ] Page `0x02` `[50]`: does it track the wheel's own display? Is it `0x80` on any firmware?
- [ ] Pages `0x01` / `0x05` `[52]`: 36 on Lynx and 30 on Aero / Xeno?
- [ ] Page `0x05` `[51]`: lock bitfield values with no password set.
- [ ] Pages `0x03` / `0x07` on Aero, slots 41–42, 47 and 48: record them through a full charge to tell a counter from a temperature and a current.
- [ ] Common `[36]`, `[37]`, `[40..45]`: values on Lynx (only Aero is recorded).
- [ ] Firmware version of the Xeno, and the 24-bit version of the Aero (expected `502.0.06`).
- [ ] Do any wheels send pages `0x20`, `0x21`, `0x23` without being asked?

Commands:

- [ ] `LdAp` frame alone for headlight, trip reset and beep on Lynx, Aero and Xeno.
- [ ] Headlight on Aero / Xeno: does `[47]` read 3 after a binary command?
- [ ] Headlight modes on Xeno: same as Aero?
- [ ] Sound-only frame on Lynx and Xeno; how loud is volume digit 1 against the key tone volume setting?
- [ ] Headlight with byte 5 = `0x00` and `0x01`: is the confirmation sound heard only for the second?
- [ ] Charge limit on Lynx: does value 10 read back as 20 (147.0 V), and does value 80 leave the setting unchanged? Range on Aero and Xeno.
- [ ] `CLEARMETER` on Lynx: does it reset the trip?
- [ ] Time sync on Lynx and Xeno: does a single frame take effect?
- [ ] Largest MTU the wheel grants, and whether a full frame then arrives in one notification.

## 13. Sources

| Project | Used for |
|---|---|
| [WheelLog](https://github.com/Wheellog/Wheellog.Android) (GPLv3) | Veteran adapter: reassembly, CRC rule, common payload, legacy ASCII commands, per-model voltage ranges |
| [FreeWheel](https://github.com/nathan234/FreeWheel) | Protocol reference and command list extracted from the official Leaperkim app v1.4.8; SoC tables; model catalogue |
| [wheeltalk](https://github.com/dimaaannn/wheeltalk) | Port of the WheelLog Veteran decoder with regression fixtures made from real frames |
| [euc_charging](https://github.com/githuba42r/euc_charging) | Veteran decoder and protocol diagrams for charge monitoring |
| [EUC Planet](https://github.com/eried/eucplanet) | Veteran protocol notes, including command frames captured from the official app on a Lynx S |

The frame layout, common payload offsets, ASCII commands and WheelLog voltage ranges in this document
trace back to WheelLog, which is licensed under GPLv3, partly through EUC Planet's write-up of it. No
code was copied; the facts are restated here with attribution to the WheelLog community.

Facts marked as coming from the official Leaperkim app or the Nosfet app were obtained by static
analysis of the Android applications and are described here in the project's own words.

The version strings in section 5 were read from the vendor's published firmware images for Lynx,
Aero and Xeno. Facts marked ▣ come from static analysis of these images and are described here in
the project's own words.

Facts marked ✅ come from this project's own BLE sessions with the wheels listed in section 1.
