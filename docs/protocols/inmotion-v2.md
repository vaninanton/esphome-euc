# Inmotion "V2" BLE protocol

Protocol reference for Inmotion electric unicycles from the V11 generation onwards
(V11, V11Y, V12, V12S, V13, V14, V9).

> **Nothing in this document has been verified on the project's own hardware yet.**
> It is compiled from open-source implementations, the captured frames published in WheelLog's unit
> tests, and a manufacturer-style spreadsheet for the V11. Treat every row according to its mark, and
> start with read-only requests.

## 1. Scope and status

| Model | Depth in this document | Basis |
|-------|------------------------|-------|
| V11, main board firmware ≥ 1.4 | Full: telemetry, state, errors, settings, commands | WheelLog, captures, spreadsheet |
| V11, main board firmware < 1.4 | Full | WheelLog, captures |
| V11Y, V12 HS/HT/PRO, V12S, V13, V13 PRO, V14, V9 | Differences only (section 12) | WheelLog, captures |
| V5, V8, V10 and other older models | Not covered: they use a different protocol | – |

## 2. Confidence legend

| Mark | Meaning |
|------|---------|
| ✅ | Verified on the project's own hardware (**none yet**) |
| ☑ | Backed by captured frames in WheelLog's unit tests |
| ◻ | From open-source code only; no capture confirms it |
| 📄 | From the manufacturer-style V11 spreadsheet (firmware 1.4.0 and higher) |
| ❓ | Unknown, inferred or disputed |

Marks can be combined: "☑ 📄" means that a capture and the spreadsheet agree. A capture in which a
field is always zero does not count as evidence for that field.

Conventions:

- Multi-byte integers are **little-endian**. `u16`, `s16`, `u32`, `s8` give width and signedness.
- Offsets count from the **start of the data field**: the byte after `cmd`, after unescaping. In an
  unescaped frame, data offset 0 is frame byte 5.
- Bit 0 is the least significant bit.

## 3. Transport

| Item | Value | Mark |
|------|-------|------|
| Role | The wheel is the peripheral and GATT server; the client is the central | ◻ |
| Service | Nordic UART `6e400001-b5a3-f393-e0a9-e50e24dcca9e` | ◻ |
| Client → wheel | Characteristic `6e400002-b5a3-f393-e0a9-e50e24dcca9e`, write without response | ◻ |
| Wheel → client | Characteristic `6e400003-b5a3-f393-e0a9-e50e24dcca9e`, notify (enable through CCCD `0x2902`) | ◻ |
| MTU | WheelLog requests 517; the value the wheel accepts is not known | ❓ |
| Pairing | WheelLog and eucWatch neither pair nor send a PIN or password | ◻ |
| Advertised name | No pattern is documented in the sources | ❓ |
| Address type (public or random) | Unknown | ❓ |

Notes:

- A V11 ≥ 1.4 real-time frame is at least 74 bytes long. With the default MTU of 23 (20 bytes of
  payload) it spans several notifications, so reassembly is mandatory.
- The service UUID does not identify the wheel: Ninebot Z wheels expose the same service. Use the car
  type response (section 7).
- WheelLog's service list shows that some wheels of this family also expose `ffe0`/`ffe5` or `ffa0`
  services. They are not needed here.

## 4. Frame format

### 4.1 Layout

```text
AA AA | flags | len | cmd | data[len - 1] | check
```

| Field | Size | Description | Mark |
|-------|------|-------------|------|
| Preamble | 2 | `AA AA`, never escaped | ☑ |
| `flags` | 1 | `0x11` identification and power-off, `0x14` everything else | ☑ |
| `len` | 1 | 1 + number of data bytes, before escaping | ☑ |
| `cmd` | 1 | Bits 0–6: command. Bit 7 is set in responses (`0x04` → `0x84`) | ☑ |
| `data` | `len - 1` | Payload | ☑ |
| `check` | 1 | XOR of `flags`, `len`, `cmd` and all data bytes, before escaping | ☑ |

An unescaped frame without its preamble is `len + 3` bytes long.

### 4.2 Escaping

After the preamble, each `AA` or `A5` byte is sent with an extra `A5` in front of it:

| Original byte | On the wire |
|---------------|-------------|
| `AA` | `A5 AA` |
| `A5` | `A5 A5` |

- `len` and `check` are calculated on the original bytes, not on the escaped ones. ☑
- The wheel also escapes the checksum: two V11 captures end in `A5 A5` for a checksum of `A5`. ☑
- Whether the wheel expects an escaped checksum **from the client** is unknown. WheelLog and RideFlux
  send it unescaped. ❓ None of the fixed frames in this document has a checksum of `AA` or `A5`, and
  neither does any volume or brightness value from 0 to 100, so the question rarely matters.

### 4.3 Reassembly

Treat notifications as a byte stream and keep the state between them. A notification may end in the
middle of a frame, or between `A5` and the byte it escapes.

State: `escaped` (bool), `aa_run` (count of consecutive bare `AA`), `body` (buffer) and `active` (bool).

```text
on disconnect: clear all state

for each byte c:
    if escaped:
        escaped = false                 # c is literal, whatever its value
    else if c == 0xA5:
        escaped = true
        aa_run = 0
        continue
    else if c == 0xAA:                  # a bare AA is always part of a preamble
        aa_run += 1
        active = (aa_run >= 2)
        body = empty
        continue

    aa_run = 0
    if not active: continue

    append c to body                    # body = flags, len, cmd, data..., check
    if size(body) == 2 and body[1] == 0:
        active = false                  # invalid length
        continue
    if size(body) >= 2 and size(body) == body[1] + 3:
        active = false
        if XOR of all bytes in body == 0:
            deliver body
```

Points that are easy to get wrong:

- **Clear the escape flag after every escaped byte.** `A5 A5 A5 AA` is two bytes, `A5` and `AA`. A
  decoder that only compares with the previous raw byte takes the third `A5` for data. WheelLog's
  unpacker can fail on frames with more than one escape for this reason.
- Do not compare the raw notification length with `len`: escapes make the frame longer on the wire.
- Since data never contains a bare `AA`, a new preamble is a safe place to resynchronise after loss.
- `len` is one byte, so a buffer of 258 bytes is enough for any frame.

### 4.4 Worked example

A V11 (firmware ≥ 1.4) real-time response, from the WheelLog test `decode with v11 settings data 1`:

```text
AA AA 14 45 84 63 1C F6 FF 00 00 53 00 4E 00 00 00 00 00 00 00 51 00 6A FD 4F 00
00 00 00 00 00 00 23 10 2F 0E FD 07 52 14 64 19 00 00 00 00 CE B0 00 CE D5 D3 00
00 28 00 00 00 00 00 49 14 00 00 00 00 00 00 00 00 00 00 27
```

It has no escaped bytes. Fields are decoded with the layout from section 8.2.

| Frame bytes | Data offset | Raw | Meaning |
|-------------|-------------|-----|---------|
| 0–4 | – | `AA AA 14 45 84` | Preamble, default flags, `len` 69 (68 data bytes), response to `0x04` |
| 5–6 | 0 | `63 1C` | 7267 → 72.67 V |
| 7–8 | 2 | `F6 FF` | −10 → −0.10 A |
| 9–14 | 4 | `00 00` `53 00` `4E 00` | 0.00 km/h; 0.83 N·m; 0.78 % PWM |
| 15–20 | 10 | zeros | Battery power 0 W, motor power 0 W, reserved |
| 21–26 | 16 | `51 00` `6A FD` `4F 00` | Pitch 0.81°; roll −6.62°; target pitch 0.79° |
| 27–32 | 22 | zeros | Acceleration/braking angle, trip distance, reserved |
| 33–36 | 28 | `23 10` `2F 0E` | Battery 41.31 %; available for riding 36.31 % |
| 37–42 | 32 | `FD 07` `52 14` `64 19` | Full range 20.45 km; speed limit 52.02 km/h; current limit 65.00 A |
| 43–46 | 38 | zeros | Reserved |
| 47–53 | 42 | `CE B0 00 CE D5 D3 00` | MOSFET 30, motor 0, battery n/a, board 30, CPU 37, IMU 35 °C, lamp n/a |
| 54–55 | 49 | `00 28` | Ambient light 0 %, lamp brightness 40 % |
| 56–60 | 51 | zeros | Reserved |
| 61–64 | 56 | `49 14 00 00` | State `0x00001449`: working, motor on, decorative light on, tail light low |
| 65–72 | 60 | zeros | No errors or warnings |
| 73 | – | `27` | XOR of frame bytes 2–72 |

Escaping, from a V11 < 1.4 capture (`decode with v11 escape data2`):

```text
wire:       AA AA 14 31 84 A5 AA 1E 81 00 ... 00 00 A5 A5
unescaped:        14 31 84    AA 1E 81 00 ... 00 00    A5
```

The voltage is `AA 1E` = 7850 → 78.50 V, and the checksum is `A5`.

## 5. Session

### 5.1 Initialisation

The wheel answers requests. No source relies on unsolicited messages.

| Step | Request | Frame | Continue when | Mark |
|------|---------|-------|---------------|------|
| 1 | Car type | `AA AA 11 02 02 01 10` | Reply received | ◻ |
| 2 | Serial number (optional) | `AA AA 11 02 02 02 13` | Reply received | ◻ |
| 3 | Versions | `AA AA 11 02 02 06 17` | Reply received | ◻ |
| 4 | Settings | `AA AA 14 02 20 20 16` | Reply received or timeout | ◻ |
| 5 | Trip statistics (optional) | `AA AA 14 03 10 00 01 06` | Reply received or timeout | ◻ |
| 6 | Start polling | See 5.2 | – | ◻ |

The request bytes match between WheelLog and eucWatch. The test captures contain only responses, so
requests are marked ◻ even where the response is ☑.

WheelLog waits for a reply only in steps 1 and 2. Waiting for the versions as well is safer, because the
real-time layout and some commands depend on them.

### 5.2 Polling

| Request | Frame | Mark |
|---------|-------|------|
| Total statistics | `AA AA 14 01 11 04` | ◻ |
| Real-time info | `AA AA 14 01 04 11` | ◻ |

| Implementation | Cadence |
|----------------|---------|
| WheelLog | Alternates the two requests: the next one shortly after each complete frame, or after about 250 ms without one |
| eucWatch | Real-time info about every 0.5 s, total statistics less often |

- Keep one request outstanding at a time and send commands between polls.
- A parked wheel does not need these rates. Whether the wheel disconnects or powers off when it is
  polled slowly, and whether polling keeps it awake, is unknown. ❓

### 5.3 After a command

WheelLog requests the settings again after every control command. No source parses a direct reply to
`0x60`, so its existence and format are unknown. ❓ Confirm a change through the settings or the state
bits, not by assuming that the write worked.

## 6. Message catalogue

| Flags | Cmd | Response | Request data | Purpose | Response mark |
|-------|-----|----------|--------------|---------|---------------|
| `0x11` | `0x02` | `0x82` | `01` | Car type | ☑ |
| `0x11` | `0x02` | `0x82` | `02` | Serial number | ☑ |
| `0x11` | `0x02` | `0x82` | `06` | Firmware versions | ☑ |
| `0x11` | `0x03` | `0x83` | `81 00`, then `82` | Power off, two steps (section 11.2) | ◻ |
| `0x14` | `0x01` | `0x81` | none | Main version; not used by WheelLog, format unknown | ❓ |
| `0x14` | `0x03` | `0x83` | none | Diagnostics; WheelLog treats all-zero data as "no fault" | ◻ |
| `0x14` | `0x04` | `0x84` | none | Real-time info | ☑ |
| `0x14` | `0x05` | `0x85` | none | Battery info | ◻ |
| `0x14` | `0x10` | `0x90` | `00 01` | Trip statistics (inferred, section 10.2) | ☑ frame, ❓ meaning |
| `0x14` | `0x11` | `0x91` | none | Total statistics | ☑ |
| `0x14` | `0x20` | `0xA0` | `20` | Settings; the response data starts with `20` | ☑ |
| `0x14` | `0x60` | `0xE0` expected | sub-command + value | Control | ❓ |

The same command number can mean different things under different flags (`0x03`), so dispatch on both.

## 7. Car type and versions

### 7.1 Car type (`0x02`, data `01`) ☑

V11 example: `AA AA 11 08 82 01 02 06 01 02 01 00 9C`

Data offsets: 0 selector (echoed), 1 main series (`02`), **2 series**, **3 type**, 4 batch, 5 feature,
6 unknown ("reverse" in WheelLog).

| Series.type | Model | Mark |
|-------------|-------|------|
| 6.1 | V11 | ☑ |
| 6.2 | V11Y | ☑ |
| 7.1 / 7.2 / 7.3 | V12 HS / V12 HT / V12 PRO | ☑ / ◻ / ☑ |
| 8.1 / 8.2 | V13 / V13 PRO | ☑ / ◻ |
| 9.1 / 9.2 | V14 50GB / V14 50S | ◻ / ☑ |
| 11.1 | V12S | ☑ |
| 12.1 | V9 | ☑ |

Compare series and type separately. Do not decode an unknown model with the V11 layout.

### 7.2 Serial number (`0x02`, data `02`) ☑

Offset 0 is the selector `02`; offsets 1–16 are ASCII. The captures have five more zero bytes. The serial
number identifies the owner's wheel: keep it out of logs and bug reports.

### 7.3 Versions (`0x02`, data `06`) ☑

After the selector `06`, the data is a list of 9-byte records:

```text
id u8 | version A: patch u16, minor u8, major u8 | version B: patch u16, minor u8, major u8
```

| Component id | Component | V11 example | Mark |
|--------------|-----------|-------------|------|
| `0x22` | Driver board | 4.3.0 | ☑ |
| `0x21` | **Main board** | 1.4.0 | ☑ |
| `0x23` | BLE module | 1.1.13 | ☑ |
| `0x24`–`0x27`, `0x2E`, `0x2F` | Seen on newer models only | – | ❓ |

- Version A is the firmware version that WheelLog shows. The meaning of version B is unknown. ❓
- The record structure is inferred from the test captures, and all of them fit it. WheelLog itself reads
  fixed offsets: the main board version is at 11 (patch), 13 (minor) and 14 (major).
- The V11 responses have three records (28 data bytes); newer models have five to seven.

### 7.4 V11 firmware rule

```text
early layout  if main_major < 2 and main_minor < 4      (main board firmware < 1.4)
new layout    otherwise                                 (main board firmware >= 1.4)
```

This is WheelLog's rule. ◻ The rule selects both the real-time layout and the light, sound and
calibration sub-commands.

## 8. Real-time info (`0x04`) for the V11

### 8.1 Choosing the layout

| Data length (`len - 1`) | Layout | State word at | Mark |
|-------------------------|--------|---------------|------|
| 48 | < 1.4, without PWM | 36 | ☑ |
| 50 | < 1.4, with PWM | 38 | ☑ |
| 68 | ≥ 1.4 | 56 | ☑ 📄 |
| Any other value | Unknown: log it, do not decode | – | – |

Use the version and the data length together. If they disagree, reject the frame: the two layouts share
only the first four fields. WheelLog looks at the version, and at the length only to separate 48 from 50.

### 8.2 Firmware ≥ 1.4 (68 data bytes)

| Offset | Type | Field | Scale, unit | Mark |
|--------|------|-------|-------------|------|
| 0 | s16 | Bus voltage | 0.01 V | ☑ 📄 |
| 2 | s16 | Bus current, positive = discharge | 0.01 A | ☑ 📄 |
| 4 | s16 | Speed | 0.01 km/h | 📄 ◻ |
| 6 | s16 | Torque | 0.01 N·m | ☑ 📄 |
| 8 | s16 | Output rate (PWM), 0–10000 | 0.01 % | ☑ 📄 |
| 10 | s16 | Battery output power | 1 W | 📄 ◻ |
| 12 | s16 | Motor output power | 1 W | 📄 ◻ |
| 14 | u16 | Reserved | – | 📄 |
| 16 | s16 | Pitch angle | 0.01° | ☑ 📄 |
| 18 | s16 | **Roll angle** (note 1) | 0.01° | 📄 ☑ |
| 20 | s16 | **Target pitch angle** (note 1) | 0.01° | 📄 ☑ |
| 22 | s16 | Acceleration/braking angle | 0.01° | 📄 |
| 24 | u16 | **Trip distance** (note 2) | 0.01 km | 📄 ❓ |
| 26 | u16 | Reserved (note 2) | – | 📄 ❓ |
| 28 | u16 | **Battery level** | 0.01 % | ☑ 📄 |
| 30 | u16 | **Battery level available for riding** (note 3) | 0.01 % | 📄 ☑ |
| 32 | u16 | **Estimated total range** (note 3) | 0.01 km | 📄 ☑ |
| 34 | s16 | Current speed limit | 0.01 km/h | ☑ 📄 |
| 36 | s16 | Current limit (bus current) | 0.01 A | ☑ 📄 |
| 38–41 | u16 × 2 | Reserved | – | 📄 |
| 42 | s8 | MOSFET temperature | raw + 80 °C (8.4) | ☑ 📄 |
| 43 | s8 | Motor temperature | raw + 80 °C | 📄 ◻ |
| 44 | s8 | Battery temperature; `00` in the captures | raw + 80 °C | 📄 ◻ |
| 45 | s8 | Board temperature | raw + 80 °C | ☑ 📄 |
| 46 | s8 | CPU temperature | raw + 80 °C | ☑ 📄 |
| 47 | s8 | IMU temperature | raw + 80 °C | ☑ 📄 |
| 48 | s8 | Lamp temperature; `00` in the captures | raw + 80 °C | 📄 ◻ |
| 49 | u8 | Ambient brightness | 1 % | 📄 ◻ |
| 50 | u8 | Lamp brightness | 1 % | ☑ 📄 |
| 51–55 | u8 × 5 | Reserved | – | 📄 |
| 56 | u32 | State word (section 9.1) | bits | ☑ 📄 |
| 60 | u64 | Errors and warnings (section 9.3) | bits | 📄 ◻ |

In both available captures the wheel is standing still, so speed, power and distance are always zero and
have no capture evidence.

Where WheelLog and the spreadsheet differ, this table follows the spreadsheet:

1. **Roll and target pitch.** WheelLog reads target pitch at 18 and roll at 20. In one capture the values
   at 16, 18 and 20 are 0.81°, −6.62° and 0.79°: the target pitch should be close to the pitch, which
   fits the spreadsheet.
2. **Trip distance.** WheelLog reads it at 26; the spreadsheet puts it at 24 and marks 26 as reserved.
   Both are zero in both captures. This needs a real ride to settle.
3. **Second battery level and range.** WheelLog takes offset 30 for the remaining range and does not name
   offset 32. In both captures the value at 30 is exactly 5.00 below the battery level (52.58 and 47.58;
   41.31 and 36.31), which fits a percentage with a 5-point reserve and not a distance. No field holds
   the *remaining* range.

### 8.3 Firmware < 1.4 (48 or 50 data bytes)

| Offset | Type | Field | Scale, unit | Mark |
|--------|------|-------|-------------|------|
| 0 | u16 | Bus voltage | 0.01 V | ☑ |
| 2 | s16 | Bus current | 0.01 A | ☑ |
| 4 | s16 | Speed | 0.01 km/h | ☑ |
| 6 | s16 | Torque | 0.01 N·m | ☑ |
| 8 | s16 | Battery power | 1 W | ☑ |
| 10 | s16 | Motor power | 1 W | ☑ |
| 12 | u16 | Trip distance | 0.01 km | ☑ |
| 14 | u16 | Estimated remaining range | 0.01 km | ☑ |
| 16 | u8 | Bits 0–6: battery level; bit 7: "battery mode", meaning unknown | 1 % | ☑, bit 7 ❓ |
| 17 | s8 | MOSFET temperature | raw + 80 °C (8.4) | ☑ |
| 18 | s8 | Motor temperature | raw + 80 °C | ◻ |
| 19 | s8 | Battery temperature; `00` in the captures | raw + 80 °C | ◻ |
| 20 | s8 | Board temperature | raw + 80 °C | ☑ |
| 21 | s8 | Lamp temperature; `00` in the captures | raw + 80 °C | ◻ |
| 22 | s16 | Pitch angle | 0.01° | ☑ |
| 24 | s16 | Target pitch angle | 0.01° | ◻ |
| 26 | s16 | Roll angle | 0.01° | ☑ |
| 28 | u16 | Current speed limit | 0.01 km/h | ☑ |
| 30 | u16 | Current limit | 0.01 A | ☑ |
| 32 | u8 | Ambient brightness | 1 % | ◻ |
| 33 | u8 | Lamp brightness | 1 % | ◻ |
| 34 | s8 | CPU temperature | raw + 80 °C | ☑ |
| 35 | s8 | IMU temperature | raw + 80 °C | ☑ |
| 36 | u16 | PWM, **only in the 50-byte variant** | 0.01 % | ☑ |
| 36 or 38 | u32 | State word (section 9.2) | bits | ☑ |
| 40 or 42 | u64 | Errors and warnings (section 9.3) | bits | ❓ |

The scale of the brightness fields is assumed to match firmware ≥ 1.4. Some captures have `00` in all
temperatures except MOSFET, motor and board.

### 8.4 Temperature encoding

```text
temperature_c = (int8)raw + 80
```

| Raw | Meaning |
|-----|---------|
| `B0` | 0 °C; also seen for the motor in every V11 capture, so probably "no sensor" there ❓ |
| `CE` | 30 °C |
| `FF` | 79 °C |
| `01` | 81 °C |
| `00` | 80 °C by the formula, but the captures use it for sensors that are not present |

- WheelLog and eucWatch use `(uint8)raw - 176`. That gives the same result up to 79 °C, but a wheel at
  81 °C would show −175 °C. The spreadsheet defines the field as `int8` with an offset of +80. 📄
- Treat `00` as "not available". The cost is that a genuine 80 °C reading is lost.

## 9. State and errors

### 9.1 State word, firmware ≥ 1.4 (u32 at offset 56)

| Bits | Byte, bits | Field | Mark |
|------|------------|-------|------|
| 0–2 | 56, 0–2 | Run mode: 0 idle, 1 working, 2 sleep, 3 locked | 📄, value 1 ☑ |
| 3–5 | 56, 3–5 | Motor controller mode; values unknown | 📄 ❓ |
| 6 | 56, 6 | **Motor active** | ☑ 📄 |
| 7 | 56, 7 | **Charging** | 📄 ◻ |
| 8 | 57, 0 | Backup battery | 📄 ❓ |
| 9 | 57, 1 | Headlight on | 📄 ❓ |
| 10 | 57, 2 | Decorative light (DRL) on | 📄 ☑ |
| 11 | 57, 3 | **Lifted** | 📄 ❓ |
| 12–14 | 57, 4–6 | Tail light: 0 off, 1 low, 2 high, 3 blinking | 📄 ☑ |
| 15 | 57, 7 | Fan running | 📄 |
| 16 | 58, 0 | Braking | 📄 |
| 17 | 58, 1 | Slowing down | 📄 |
| 18 | 58, 2 | Firmware update (DFU) mode | 📄 |
| 19–31 | – | Reserved | 📄 |

**Disputed: the bits of byte 57.** WheelLog does not know about the backup battery bit. It reads
byte 57 as bit 0 low beam, bit 1 high beam, bit 2 lifted, bits 3–4 tail light and bit 5 firmware update,
one position lower than the spreadsheet. The captures favour the spreadsheet:

| Evidence | Spreadsheet reading | WheelLog reading |
|----------|---------------------|------------------|
| Both ≥ 1.4 captures have byte 57 = `14` | Decorative light on, tail light low | Lifted, tail light high |
| Settings from the same test have the decorative light enabled | Consistent | Not reflected |
| A < 1.4 capture has `0A`: decorative light on, tail light low | Same state, moved up by one bit | Different state |

Until a real wheel settles this, do not base automations on "lifted" or "headlight on" for firmware ≥ 1.4.
Bit 6 of byte 56 is "motor active", not "lifted"; all sources agree on that.

**Run mode.** WheelLog's comment lists the modes as "lock, drive, shutdown, idle" without numbers, and
RideFlux numbers them in that order (0 = lock). The spreadsheet's numbering is used here. Every V11
capture has the value 1, which is "working" or "drive" in both versions.

### 9.2 State word, firmware < 1.4 (u32 at offset 36 or 38)

| Bits | Field | Mark |
|------|-------|------|
| 0–2 | Run mode, presumably as in 9.1 | ☑ value 1, others ❓ |
| 3–5 | Motor controller mode | ◻ ❓ |
| 6 | Motor active | ☑ |
| 7 | Charging | ◻ |
| 8 | Headlight on | ☑ |
| 9 | Decorative light on | ☑ |
| 10 | Lifted | ◻ |
| 11–12 | Tail light | ☑ |
| 13 | Fan running | ☑ |
| 14–31 | Unknown | ❓ |

### 9.3 Errors and warnings (u64)

Bit numbers count from the start of the 8-byte field. For firmware ≥ 1.4 the field starts at offset 60. 📄
Every V11 capture has all bits clear, so none of them has capture evidence.

| Byte (≥ 1.4) | Field bits | Meaning, from bit 0 to bit 7 of the byte |
|--------------|------------|------------------------------------------|
| 60 | 0–7 | Sensor or link errors: phase current; bus current; motor Hall; battery; IMU; motor controller link 1; motor controller link 2; BLE link 1 |
| 61 | 8–15 | BLE link 2; temperature sensors of MOSFET, motor, battery, board; fan; real-time clock; external ROM |
| 62 | 16–23 | Bus voltage sensor; battery voltage sensor; cannot power off; **cannot charge (bit 19)**; 4 reserved |
| 63 | 24–31 | Reserved |
| 64 | 32–39 | Under-voltage; over-voltage; over-current level (2 bits); low battery level (2 bits); MOSFET over-temperature; motor over-temperature |
| 65 | 40–47 | Battery over-temperature; board over-temperature; over-speed; output saturation; motor spin; motor blocked; posture; risky behaviour |
| 66 | 48–55 | Motor has no load; no self-test; software combination; power key held; forced DFU; device locked (bit 53); CPU over-temperature; IMU over-temperature |
| 67 | 56–63 | Hardware combination; fan speed low; **some batteries not working (58)**; **battery calibration error (59)**; **battery warning level (60–61)**; warning already handled; reserved |

Bytes 60–63 are errors, bytes 64–67 are warnings.

**Battery warning level** (main board firmware 1.4.15 and higher 📄). It matters most for a wheel that
charges unattended:

| Level | Meaning |
|-------|---------|
| 0 | No warning |
| 1 | Battery failure |
| 2 | The left and right packs have different voltages: use one original charger only, do not leave the wheel unattended |
| 3 | Danger: stop charging, unplug the charger, move the wheel to a safe place, contact the dealer |

**Disputed: the start offset.** WheelLog reads the errors from offset 61 and RideFlux from 48.

- 48 is the lamp temperature in both the spreadsheet and WheelLog, so it cannot be right for this layout.
- WheelLog places the warnings three bytes after its start, at 64, exactly where the spreadsheet has them.
  Bits 32–55 therefore match. The errors (bits 0–19) are one byte apart, and in the last byte WheelLog
  has the "hardware combination" and "fan speed low" bits one position higher.
- The spreadsheet's layout fills the frame exactly: 60 + 8 = 68 data bytes.

For firmware < 1.4 the same structure is likely but not documented. State word plus 8 bytes gives
36 + 12 = 48 and 38 + 12 = 50, again an exact fit, so the field probably starts at 40 or 42. ❓ WheelLog
starts one byte later there too.

## 10. Other responses

### 10.1 Total statistics (`0x11`, 24 data bytes)

| Offset | Type | Field | Scale, unit | Mark |
|--------|------|-------|-------------|------|
| 0 | u32 | Total distance | 0.01 km | ☑ |
| 4 | u32 | Energy used | Unit not confirmed; WheelLog's notes divide by 100 | ❓ |
| 8 | u32 | Energy recovered | As above | ❓ |
| 12 | u32 | Total ride time | 1 s | ☑ |
| 16 | u32 | Total power-on time | 1 s | ☑ |
| 20 | u8 × 2 | Unknown | – | ❓ |
| 22 | u16 | Matches the current trip distance in the V11, V11Y and V14 captures, not in the V9 one | 0.01 km | ❓ |

### 10.2 Trip statistics (`0x10`, 42 data bytes)

No implementation parses this message. The end of it mirrors the total statistics: in the V11 capture
the distance equals the trip distance of the real-time frame, and the two times are plausible for it.

| Offset | Type | Field | V11 example | Mark |
|--------|------|-------|-------------|------|
| 0 | u8 × 2 | Echo of the request data, `00 01` | – | ☑ |
| 2–21 | – | Unknown | – | ❓ |
| 22 | u32 | Trip distance, 0.01 km | 479 → 4.79 km | ❓ |
| 26, 30 | u32 × 2 | Energy used and recovered, unit as in 10.1 | 29374, 5035 | ❓ |
| 34, 38 | u32 × 2 | Ride time and power-on time, s | 1167, 1707 | ❓ |

### 10.3 Battery info (`0x05`)

Request: `AA AA 14 01 05 10`. WheelLog has a parser but never sends the request and discards the values;
there are no captures. Everything here is ◻, including the scales, which are assumptions. Use for
diagnostics only.

| Offset | Type | Field |
|--------|------|-------|
| 0 | u16 | Battery 1 voltage, presumably 0.01 V |
| 2 | – | Not parsed (possibly current) |
| 4 | s8 | Battery 1 temperature, presumably encoded as in 8.4 |
| 5 | bits | Bit 0: data valid; bit 1: battery enabled |
| 6 | bits | Bits 0 and 1: two work status flags |
| 7 | – | Not parsed |
| 8–15 | – | Battery 2, same structure |
| 16 | u16 | Charge voltage, presumably 0.01 V |
| 18 | u16 | Charge current, presumably 0.01 A |

### 10.4 Settings (`0x20`) for the V11

The captures have 25 data bytes (firmware 1.1.64) and 29 data bytes (from a test that uses the ≥ 1.4
real-time length). The structure is confirmed by plausible captured values; WheelLog's tests do not check
individual settings.

| Offset | Type | Field | Scale, unit | Mark |
|--------|------|-------|-------------|------|
| 0 | u8 | Echo of the request data, `20` | – | ☑ |
| 1 | u16 | Maximum speed | 0.01 km/h | ☑ |
| 3 | s16 | Pedal zero angle | 0.01° | ☑ |
| 5 | u4 + u4 | Low nibble: drive mode (comfort/classic). High nibble: ride mode ("fancier") | – | ◻ |
| 6 | u8 | Pedal sensitivity, comfort | 1 % | ☑ |
| 7 | u8 | Pedal sensitivity, classic | 1 % | ☑ |
| 8 | u8 | Volume | 1 % | ☑ |
| 9 | u32 | Audio id | – | ◻ |
| 13 | u16 | Auto-off delay | 1 s | ☑ |
| 15 | u8 | Decorative light mode | – | ◻ |
| 16 | u8 | Auto headlight, lower threshold | – | ◻ |
| 17 | u8 | Auto headlight, upper threshold | – | ◻ |
| 18 | u8 | Headlight brightness | 1 % | ☑ |
| 19 | u8 | Split mode: acceleration | 1 % | ◻ |
| 20 | u8 | Split mode: braking | 1 % | ◻ |
| 21–24 | 2-bit fields | See below | – | ◻ |
| 25 | bit 0 | Split mode on; only if there are more than 25 data bytes | – | ◻ |
| 26–28 | – | Unknown | – | ❓ |

| Offset | Bits 0–1 | Bits 2–3 | Bits 4–5 | Bits 6–7 |
|--------|----------|----------|----------|----------|
| 21 | Sound on (0 = muted) | Decorative light | Handle button (0 = disabled) | Auto headlight |
| 22 | Auto brightness | **Lock** | Transport mode | Load detection |
| 23 | No-load detection | Low-battery mode | Quiet fan | Fan (WheelLog: "to test") |
| 24 | Unknown | Unknown | Unknown | Unknown |

Treat any non-zero value of a 2-bit field as "on".

**There is no charge limit.** No source contains a setting for maximum charge voltage or state of charge.
Limiting the charge requires switching the charger itself.

## 11. Control commands (V11)

All commands use flags `0x14` and command `0x60`:

```text
AA AA 14 <len> 60 <sub-command> <value...> <check>
```

Every checksum below was recalculated. Where eucWatch has the same fixed frame, it matches. The test
captures contain no command frames, so **every command is ◻ at best**.

### 11.1 Lights, sound and comfort

| Function | On, or example | Off | Sub-command and value |
|----------|----------------|-----|-----------------------|
| Headlight, firmware ≥ 1.4 | `AA AA 14 03 60 50 01 26` | `AA AA 14 03 60 50 00 27` | `50`, 0/1 |
| Headlight, firmware < 1.4 | `AA AA 14 03 60 40 01 36` | `AA AA 14 03 60 40 00 37` | `40`, 0/1 |
| Decorative light (DRL) | `AA AA 14 03 60 2D 01 5B` | `AA AA 14 03 60 2D 00 5A` | `2D`, 0/1 |
| Auto headlight | `AA AA 14 03 60 2F 01 59` | `AA AA 14 03 60 2F 00 58` | `2F`, 0/1 |
| Headlight brightness | 50 %: `AA AA 14 03 60 2B 32 6E` | 0 %: `AA AA 14 03 60 2B 00 5C` | `2B`, u8 % |
| Beep, firmware ≥ 1.4 | `AA AA 14 04 60 51 18 01 38` | – | `51`, sound id, `01` |
| Beep, firmware < 1.4 | `AA AA 14 04 60 41 18 01 28` | – | `41`, sound id, `01` |
| Volume | 50 %: `AA AA 14 03 60 26 32 63` | 0 %: `AA AA 14 03 60 26 00 51` | `26`, u8 % |
| Mute (**inverted**) | Muted: `AA AA 14 03 60 2C 00 5B` | Sound on: `AA AA 14 03 60 2C 01 5A` | `2C`, 0 = muted |
| Fan | `AA AA 14 03 60 43 01 35` | `AA AA 14 03 60 43 00 34` | `43`, 0/1 |
| Quiet fan | `AA AA 14 03 60 38 01 4E` | `AA AA 14 03 60 38 00 4F` | `38`, 0/1 |
| USB port (eucWatch only) | `AA AA 14 03 60 3C 01 4A` | `AA AA 14 03 60 3C 00 4B` | `3C`, 0/1 |

- Sound id `18` is what WheelLog plays as the horn. Other ids are not documented.
- On firmware ≥ 1.4 the old light sub-command `40` must not be used: on V12 models it sets the split mode
  sensitivity, and its effect on a newer V11 is unknown.
- `01` after the sound id is constant in WheelLog; newer models get `64` there, which may be a volume.

### 11.2 Security and power

| Function | On, or example | Off | Sub-command and value |
|----------|----------------|-----|-----------------------|
| Lock | `AA AA 14 03 60 31 01 47` | `AA AA 14 03 60 31 00 46` | `31`, 0/1 |
| Transport mode | `AA AA 14 03 60 32 01 44` | `AA AA 14 03 60 32 00 45` | `32`, 0/1 |
| Auto-off delay | 10 min: `AA AA 14 04 60 28 58 02 02` | 240 min: `AA AA 14 04 60 28 40 38 20` | `28`, u16 seconds |

**Power off** uses flags `0x11` and command `0x03`, in two steps:

| Step | Direction | Frame |
|------|-----------|-------|
| 1 | Client → wheel | `AA AA 11 03 03 81 00 90` |
| 2 | Wheel → client | Any valid frame with flags `0x11` and command `0x83` |
| 3 | Client → wheel | `AA AA 11 02 03 82 92` |

Send step 3 only after the reply, and give up after a timeout. No source
shows a way to switch the wheel back on over BLE.

### 11.3 Ride behaviour

These are documented so that the frames can be recognised. **Do not expose them by default** (section 13).

| Function | Example | Sub-command and value |
|----------|---------|-----------------------|
| Maximum speed | 25 km/h: `AA AA 14 04 60 21 C4 09 9C` | `21`, u16 in 0.01 km/h |
| Pedal zero angle | 2.00°: `AA AA 14 04 60 22 C8 00 9A` | `22`, s16 in 0.01° |
| Classic (1) or comfort (0) mode | `AA AA 14 03 60 23 01 55` | `23`, 0/1 |
| "Fancier"/performance mode | `AA AA 14 03 60 24 01 52` | `24`, 0/1 |
| Pedal sensitivity | 100 %: `AA AA 14 04 60 25 64 64 55` | `25`, two u8 (probably comfort, classic) |
| Handle button (**inverted**) | Disabled: `AA AA 14 03 60 2E 01 58` | `2E`, 1 = disabled |
| Load detection (eucWatch only) | `AA AA 14 03 60 36 01 40` | `36`, 0/1 |
| Low-battery ("go home") mode | On: `AA AA 14 03 60 37 01 41`, off: `AA AA 14 03 60 37 00 40` | `37`, 0/1 |
| Split mode | `AA AA 14 03 60 3E 01 48` | `3E`, 0/1 |
| Split mode sensitivity | – | `3F`, acceleration u8, braking u8 |
| **Never send:** calibration | Frames are deliberately not given | `42` (firmware < 1.4), `52` (≥ 1.4) |

- Values are little-endian in WheelLog and eucWatch. RideFlux sends the 16-bit ones big-endian, which
  contradicts both and the settings response.
- Sub-command `3E` is ambiguous: WheelLog sends one byte for split mode and four bytes (two u16) for the
  alarm speeds, and notes the conflict.
- A maximum speed of 23 km/h produces a checksum of `A5`, which needs the answer to the escaping
  question in section 4.2.

## 12. Other models

The framing, session, identification and total statistics are the same. Real-time info, settings and some
commands differ. In WheelLog's `InmotionAdapterV2.java`, look for `parseRealTimeInfo<Model>` and
`parseSettings<Model>`; every model except V12 HT, V13 PRO and V14 50GB has
captures in `InmotionAdapterV2Test.kt`.

**V12 HS / HT / PRO** (7.x). 66 bytes of real-time data. The first 14 bytes match V11 ≥ 1.4; WheelLog has
the battery level at 24, temperatures from 40 and the state from 54. There are two beams, so the light
(`50`) and brightness (`2B`) commands take two values. Settings have 43 bytes. Split mode uses `42` and
`40`, which mean something else on the V11.

**V13 / V13 PRO** (8.x). 88 bytes of real-time data. Only voltage and current keep their place: speed is at
8, two battery levels are at 34 and 36, temperatures start at 58 and the state at 74. WheelLog marks
several fields "not sure". Settings have 39 bytes, and `21` carries the maximum and the alarm speed.

**V14 50GB / 50S** (9.x). The same size and general layout as the V13, but torque, PWM, power and trip
distance are elsewhere. Settings are close to the V13. Its version response lists four extra components,
possibly battery packs. ❓

**V11Y** (6.2). Despite the name, this is **not** a V11 variant at the protocol level: the 88-byte layout and
the settings follow the V14. Do not match it by the prefix "V11".

**V12S** (11.1) and **V9** (12.1). 86 bytes of real-time data; WheelLog uses the V11Y offsets for it. The
settings response has 43 bytes, and WheelLog reads it like the V11Y one.

Two warnings for contributors:

- The roll, state and error offsets in WheelLog's parsers for these models may have the same shifts as
  described for the V11 in sections 8.2 and 9. There is no spreadsheet for them, so check on hardware.
- The temperature formula from section 8.4 probably applies to all of them. ❓

## 13. Safety

A unicycle balances under its rider. A wrong command at the wrong moment can cause a fall.

| Group | Commands | Recommended default |
|-------|----------|---------------------|
| Read only | All requests in sections 5 and 6 except power off | Enabled |
| Harmless at home | Lights, brightness, beep, volume, mute, quiet fan | Enabled or optional |
| Changes availability | **Lock, power off**, transport mode, auto-off delay | Explicit opt-in only |
| Reduces cooling or protection | Fan off, load detection | Not exposed |
| Ride behaviour | Maximum speed, pedal angle, sensitivity, modes, split mode, handle button, low-battery mode | Not exposed |
| **Never send** | Calibration (`42`/`52`), firmware update (DFU) | Never |

Recommendations:

- Refuse lock, power off and transport mode if the speed is not zero or if the last real-time frame is
  older than a few seconds. Checking "motor active" as well is stricter, but it can also be set on a wheel
  that stands still.
- Send no command until the model and the firmware version are known.
- Do not repeat commands automatically after a reconnect.
- The protocol has no authentication in any source: anyone in BLE range can probably send the same
  commands. The lock is not theft protection.
- A connected client may keep the official app from connecting. Offer a way to release the connection.

## 14. Smart-home relevance

What matters for a wheel parked at home, on or off a charger:

| Need | Message | V11 ≥ 1.4 | V11 < 1.4 |
|------|---------|-----------|-----------|
| Battery level | Real-time `0x04` | u16 at 28 | u8 at 16, bits 0–6 |
| Battery voltage, current | Real-time `0x04` | 0, 2 | 0, 2 |
| Charging | Real-time `0x04` | Byte 56, bit 7 | State word, bit 7 |
| Charge voltage and current | Battery info `0x05` | Unconfirmed | Unconfirmed |
| Board and MOSFET temperature | Real-time `0x04` | 45 and 42 | 20 and 17 |
| Battery temperature | Real-time `0x04` | 44, `00` in captures | 19, `00` in captures |
| Battery safety warning | Real-time `0x04` | Bits 58–61 of the field at 60 (level from 1.4.15) | Unknown |
| "Cannot charge" error | Real-time `0x04` | Bit 19 of the field at 60 | Probably the same bit |
| Total distance | Total statistics `0x11` | u32 at 0 | u32 at 0 |
| Lock state | Settings `0x20` | Byte 22, bits 2–3 | Byte 22, bits 2–3 |
| Lock, power off | Commands, section 11.2 | Opt-in | Opt-in |
| Headlight | Command, section 11.1 | `50` | `40` |
| Find the wheel | Beep, section 11.1 | `51` | `41` |

- To stop charging at a chosen level, switch the charger with a smart plug and use the battery level.
  The wheel has no known limit of its own.
- Whether the bus current includes the charge current while parked is unknown. ❓ Do not derive the charge
  power from it before checking.
- Never make this integration the only protection against overcharging.

## 15. Open questions

To be checked on a real V11, read-only items first:

- [ ] Firmware: which main board, driver and BLE versions does the wheel report, and is the real-time data
      68 bytes long?
- [ ] Which address type (public or random) and which name does it advertise? Does it advertise while
      switched off, and while charging?
- [ ] Which MTU does it accept, and how are frames split into notifications?
- [ ] Does it disconnect or switch off when it is not polled? Does polling keep it awake?
- [ ] Is the charging bit (byte 56, bit 7) set on the charger? What are the sign and value of the current?
- [ ] Byte 57: which bits change with the headlight, the decorative light and lifting the wheel?
- [ ] Run mode: is it 0 idle, 1 working, 2 sleep, 3 locked? Compare the unlocked and the locked wheel.
- [ ] Trip distance at 24 or 26? Compare after a short ride.
- [ ] Roll at 18 and target pitch at 20? Tilt the wheel sideways by hand.
- [ ] Error field: does it start at 60 (spreadsheet), 61 (WheelLog) or 48 (RideFlux)? Compare the bytes
      when a harmless warning appears, for example "device locked" (bit 53).
- [ ] Does the wheel answer battery info `0x05`, and do its values match the official app?
- [ ] Are the battery, motor and lamp temperatures ever anything other than `00` or `B0`?
- [ ] Is there a response to `0x60` commands, and does it report success?
- [ ] Does the wheel expect an escaped checksum in requests?
- [ ] What are the units of the energy counters in `0x10` and `0x11`?
- [ ] Is a firmware < 1.4 wheel available to anyone, to check the error field at 40 or 42?

When contributing captures, send the raw notifications in hex, the firmware versions and what the wheel was
doing. Remove the serial number response and the MAC address.

## 16. Sources

| Source | Used for |
|--------|----------|
| [WheelLog, `InmotionAdapterV2.java`](https://github.com/Wheellog/Wheellog.Android/blob/master/app/src/main/java/com/cooper/wheellog/utils/InmotionAdapterV2.java) (GPLv3) | Framing, session, layouts, commands |
| [WheelLog, `InmotionAdapterV2Test.kt`](https://github.com/Wheellog/Wheellog.Android/blob/master/app/src/test/java/com/cooper/wheellog/utils/InmotionAdapterV2Test.kt) (GPLv3) | Captured frames and expected values |
| "V11 Realtime Info Definition (V1.4.0 and higher)" | Real-time layout, state, errors and warnings. An undated spreadsheet in the style of manufacturer documentation; its origin is not confirmed |
| [eucWatch, `eucInmotionV2.js`](https://github.com/enaon/eucWatch) and its [pull request 30](https://github.com/enaon/eucWatch/pull/30) | Second source for request and command bytes, polling, escaping |
| [RideFlux](https://github.com/zero2005x/RideFlux) (GPL-3.0-or-later) | Secondary source for state and error naming |

This document describes facts about the protocol in its own words. No source code was copied from the
projects above.
