# GULI "HW Smart Charger" BLE protocol

BLE protocol of the GULI **HW Smart Charger** (vendor app module `hwcdq`, default
advertised name prefix `HWCDQBLE_NIUB`), a fast charger used with electric unicycles.

> **Warning.** This protocol can change calibrations and hard limits of a mains-powered device that
> is connected to a lithium battery. Read [Safety](#12-safety) before sending any write.

## 1. Scope and tested hardware

| Unit | Firmware string | Role |
|---|---|---|
| Project unit | `tps_2.2.4` | Primary reference: live traffic captures and a working BLE client |
| Third-party unit | `tps_2.0.1` | Independent live capture, see [Sources](#15-sources) |

Other firmware revisions and power modules may differ. The vendor app serves several device
families; only `hwcdq` is covered here. A second Android app, Roger Charger, controls the same family
and speaks the same protocol, using a small subset of it. ◻

## 2. Confidence legend

| Mark | Meaning |
|---|---|
| ✅ | Verified on the project's own hardware |
| ☑ | Verified by a third-party live capture |
| ◻ | Derived from decompilation of the vendor app or the Roger Charger app, not live-verified |
| ❓ | Unknown |

## 3. Transport

The charger exposes a transparent BLE-to-UART bridge. ✅

| Item | UUID (`0000xxxx-0000-1000-8000-00805f9b34fb`) | Direction | Confidence |
|---|---|---|---|
| Service | `FFE1` | — | ✅ |
| Characteristic `FFE2` | notify | charger → client | ✅ |
| Characteristic `FFE3` | write | client → charger | ✅ |

| Characteristic | Declared properties on `tps_2.2.4` | Confidence |
|---|---|---|
| `FFE2` | `0x3E`: read, write without response, write, notify, indicate | ✅ |
| `FFE3` | `0x0C`: write without response, write | ✅ |

Note that `FFE1` is the **service** here, unlike many UART bridges where `FFE0` is the service and
`FFE1` a characteristic.

| Behaviour | Detail | Confidence |
|---|---|---|
| Advertisement | Contains the service UUID `FFE1` and the complete local name | ✅ |
| Device name | The advertised name is the user-defined `BleName`: a renamed charger no longer matches the `HWCDQBLE_NIUB` prefix, so filter by service UUID or address | ✅ |
| Write type | The vendor app writes to `FFE3` with Write Without Response | ✅ |
| Alternative path | The Roger Charger app uses `FFE2` alone: it enables indications (CCCD `0x0002`) and sends requests to `FFE2` with Write With Response. The declared properties allow this; it has not been tried on the project unit | ◻ |
| Byte stream | Frame boundaries do not depend on BLE packets: buffer the input and cut frames by the length byte | ✅ |
| Split writes | A 36-byte request sent as two writes (20 + 16 bytes) is accepted | ✅ |
| MTU | The vendor app negotiates a larger MTU (the charger offers 256); long responses then arrive in one notification | ✅ |
| MTU, Roger Charger app | Requests 256 before service discovery and continues with the default MTU if that fails | ◻ |
| Idle timeout | The charger drops the link after about 10 s without traffic, so a client must keep polling | ☑ |

## 4. Frame format

The same format is used in both directions. ✅

```
[ LEN ][ CMD ][ PAYLOAD (0..N) ][ CHK ]
```

| Field | Size | Meaning |
|---|---|---|
| `LEN` | 1 | Number of bytes that follow it: `len(PAYLOAD) + 2`. Total frame size is `LEN + 1` |
| `CMD` | 1 | Command code or field id |
| `PAYLOAD` | `LEN - 2` | Body |
| `CHK` | 1 | `(CMD + sum(PAYLOAD)) & 0xFF`. `LEN` is **not** included |

- No preamble and no escaping. ✅
- Multi-byte numbers are little-endian; floats are IEEE 754 `float32`. ✅
- Strings are fixed-length raw bytes; do not assume a NUL terminator. ◻ `BleName` in `CONFIG` is
  padded with NUL bytes. ✅
- CRC-32 is used only for firmware updates. ◻

### Worked example

Setting the output voltage to 151.2 V: ✅

```
06 07 33 33 17 43 C7
│  │  └─────┬───┘ └─ CHK = (0x07 + 0x33 + 0x33 + 0x17 + 0x43) & 0xFF = 0xC7
│  │        └─────── 151.2 as float32 LE
│  └──────────────── id 0x07, output voltage
└─────────────────── LEN = 4 payload bytes + 2
```

A request without a body has `LEN = 2` and `CHK = CMD`, for example `02 06 06`.

## 5. Responses and write acknowledgement

The response code **echoes the request code** (`0x01 → 0x01`, `0x06 → 0x06`, write `id` → `id`). ✅ ☑

The vendor app's code suggests a "response = 2 × request" rule (`0x05 → 0x0A`). Live units do not
follow it. ◻ The Roger Charger app matches responses by the echoed code. ◻

Every write is answered with a 4-byte frame: ✅

```
[ 03 ][ id ][ status ][ CHK ]        status: 01 = accepted, 00 = rejected
```

| Example | Meaning |
|---|---|
| `03 07 01 08` | Voltage setpoint accepted ✅ |
| `03 08 01 09` | Current setpoint accepted ✅ |
| `03 0B 01 0C` | Power-on output flag accepted ✅ |
| `03 0C 01 0D` | Output switch accepted ✅ |
| `03 14 01 15` | Auto-stop accepted ✅ |

- The acknowledgement carries the id, so no other request correlation is needed. ✅
- No read response is 4 bytes long, so `LEN = 3` identifies an acknowledgement or a password
  status. ✅
- A rejection (`status = 00`) of a field write has not been observed. ❓ The Roger Charger app does not
  check the status of field writes; it re-reads the state instead. ◻

## 6. Commands

| Action | `CMD` | Request body | Full request | Response body | Confidence |
|---|---|---|---|---|---|
| `get_fw_ver` | `0x01` | empty | `02 01 01` | Version string, no terminator | ✅ ☑ |
| `check_pass` | `0x02` | 33 bytes, see [Password](#10-password) | `23 02 …` | 1 status byte | ✅ ☑ |
| `change_pass` | `0x03` | 2 × 36 bytes | `4A 03 …` | 1 status byte | ☑ |
| `get_sn` | `0x04` | empty | `02 04 04` | 16 bytes, binary (not ASCII) | ✅ ☑ |
| `get_config` | `0x05` | empty | `02 05 05` | [`CONFIG`](#7-config-structure) | ✅ |
| `get_values` | `0x06` | empty | `02 06 06` | [`VALUES`](#9-values-telemetry) | ✅ |
| `save_config` | field id `0x07`–`0x30` | field value | see below | status byte, `CMD` = id | ✅ |
| `up_fw` | `0x00` + chunks | firmware image | do not send | — | ◻ |

Version response example: `0B 01 74 70 73 5F 32 2E 32 2E 34 AB` = `tps_2.2.4`. ✅

There are no dedicated "set voltage" or "set current" commands: a setting is written as
`save_config(id, value)`, where **`CMD` is the field id itself**. ✅

### Write frame forms

| Value type | Frame | Confidence |
|---|---|---|
| float32 | `06 id b0 b1 b2 b3 CHK` | ✅ |
| flag / uint8, padded to 4 bytes (vendor app form) | `06 id vv 00 00 00 CHK` | ✅ |
| flag / uint8, single byte | `03 id vv CHK` | ❓ on `tps_2.2.4` |
| uint16 | `04 id lo hi CHK` | ◻ |
| string (`BleName`), variable length | `n+3 1E c1 … cn 00 CHK`, `n` = 1–22 ASCII characters plus one NUL | ◻ |

The firmware takes a flag from the first body byte. `LEN` must always match the number of body
bytes actually sent.

A written setting takes effect immediately and is visible in the next `get_config`. No "apply" or
"save" command is needed. ✅ ☑

## 7. CONFIG structure

Response to `02 05 05`.

| Firmware | `LEN` | Body | Frame | Confidence |
|---|---|---|---|---|
| `tps_2.2.4` | `0x69` | 103 bytes | 106 bytes | ✅ |
| `tps_2.0.1` | `0x67` | 101 bytes (the last two one-byte fields are absent) | 104 bytes | ☑ |
| `tft_1.1.5` (simulator built into the Roger Charger app) | `0x65` | 99 bytes | 102 bytes | ◻ |

A client should accept different lengths and read a field only if the body contains it.

**Body** is the offset inside the body; **Frame** is the offset from the `LEN` byte
(`Frame = Body + 2`). ☠ marks fields that a general-purpose client must never write.

The frame length and the float/flag boundaries match live data ✅. The **Conf.** column rates the
*meaning* of each field. Names follow the vendor app's internal names.

| Body | Frame | Type | Name | Unit | Write id | ☠ | Conf. | Meaning / observed on `tps_2.2.4` |
|---:|---:|---|---|---|---|:---:|:---:|---|
| 0 | 2 | float32 | `OutputVoltage` | V | `0x07` | | ✅ | Output voltage setpoint |
| 4 | 6 | float32 | `OutputCurrent` | A | `0x08` | | ✅ | Output current setpoint |
| 8 | 10 | float32 | `OfflineVoltage` | V | `0x09` | | ◻ | Output voltage while the power supply is in the offline state, see below; 53.0 |
| 12 | 14 | float32 | `OfflineCurrent` | A | `0x0A` | | ◻ | Output current in the offline state; 10.0 |
| 16 | 18 | uint8 | `PowerOffAtStartup` | flag | `0x0B` | | ☑ | `1` = do **not** enable output at power-on (write and read-back ✅) |
| 17 | 19 | float32 | `VoltageCalibration` | — | `0x0D` | ☠ | ◻ | Factory calibration of the output voltage, a dimensionless coefficient; about 3 |
| 21 | 23 | float32 | `VoltageFeedbackCalibration` | — | `0x0E` | ☠ | ◻ | Factory calibration of the reported voltage, a dimensionless coefficient; about 3 |
| 25 | 27 | float32 | `CurrentCalibration` | — | `0x0F` | ☠ | ◻ | Factory calibration, a coefficient; 1.0 |
| 29 | 31 | float32 | `CurrentFeedbackCalibration` | — | `0x10` | ☠ | ◻ | Factory calibration, a coefficient; 1.0 |
| 33 | 35 | float32 | `MaxVoltage` | V | `0x11` | ☠ | ☑ | Voltage limit; 178.0 |
| 37 | 39 | float32 | `MaxCurrentSingle` | A | `0x12` | ☠ | ☑ | Current limit per power module; 18.0 |
| 41 | 43 | uint8 | `AutoStop` | flag | `0x14` | | ◻ | Switch the output off after charging, see below (write acknowledged ✅) |
| 42 | 44 | float32 | `ShutdownCurrent` | A | `0x15` | | ✅ | Cut-off current of auto-stop; 0.1, 0.5. Write and readback verified on `tps_2.2.4` |
| 46 | 48 | uint8 | `FactoryParameters` | flag | `0x16` | ☠ | ◻ | Access to factory parameters; 0 |
| 47 | 49 | uint8 | `TempProtect` | °C | `0x17` | | ☑ | Protection temperature, where the output current starts to decrease ◻; 75 |
| 48 | 50 | uint8 | `DisplayOption` | code | `0x19` | | ◻ | Screen layout variant; 0 |
| 49 | 51 | uint8 | `ProtectionCutOff` | °C | `0x1A` | | ☑ | Full cut-off temperature, where the current drops almost to 0 ◻; 80 |
| 50 | 52 | uint8 | `FanBoost` | °C | `0x1B` | | ☑ | Fan boost temperature; 40 |
| 51 | 53 | uint8 | `FanMaxSpeed` | °C | `0x1C` | | ☑ | Fan full-speed temperature; 55 |
| 52 | 54 | string(23) | `BleName` | — | `0x1E` | | ◻ | User-defined device name, up to 22 ASCII characters, NUL-padded; also the advertised name ✅ |
| 75 | 77 | uint8 | `TwoStageChargingEnabled` | flag | `0x20` | | ◻ | Two-stage charging (write and read-back ✅) |
| 76 | 78 | float32 | `SecondaryVoltage` | V | `0x21` | | ◻ | Second-stage voltage, see below; 151.0, 151.2 |
| 80 | 82 | float32 | `SecondaryCurrent` | A | `0x22` | | ◻ | Second-stage current, see below; 2.0, 5.0 |
| 84 | 86 | uint8 | `ButtonControl` | flag | `0x23` | | ◻ | On-device screen and button control (write acknowledged ✅); 1 |
| 85 | 87 | uint8 | `ControlOptions` | code | `0x25` | | ◻ | Input device, see below; 3 |
| 86 | 88 | uint8 | `SoftStartCoefficient` | code | `0x26` | | ◻ | Soft-start coefficient; 2, 5 |
| 87 | 89 | uint16 | `LimitPower` | W | `0x27` | | ◻ | Output power limit, `0` = unlimited; 0 |
| 89 | 91 | uint16 | `MaxPower` | W | `0x29` | ☠ | ☑ | Maximum power; 2400 |
| 91 | 93 | string(8) | `DisplayLanguage` | — | `0x2A` | | ◻ | On-device UI language; `en` |
| 99 | 101 | uint8 | `PowerModuleType` | code | `0x2B` | ☠ | ◻ | Power module type, see below; 0 |
| 100 | 102 | uint8 | `ExtensionInterface` | code | `0x2E` | ☠ | ◻ | Extension bus, see below; 0 |
| 101 | 103 | uint8 | `MultiUnitCurrentMode` | code | `0x2F` | | ◻ | Current sharing, see below; 0 |
| 102 | 104 | uint8 | `LcdType` | code | `0x30` | | ◻ | Display type, see below; 4 |

Apart from the calibration coefficients, all floats are physical values in volts and amperes, with no
integer scaling. ✅

### Charging logic ◻

From the help texts of the vendor app. The Roger Charger app has no screen for any of these settings.

| Setting | Behaviour |
|---|---|
| `AutoStop`, `ShutdownCurrent` | The output is switched off when the output current stays below `ShutdownCurrent` for 5 minutes |
| `TwoStageChargingEnabled` | When the output reaches `SecondaryVoltage`, the current changes to `SecondaryCurrent` |
| `SecondaryVoltage` < 0 | Offset from the voltage setpoint: setpoint 53 V and −1 V give 52 V |
| `SecondaryCurrent` < 0 | Reduction in percent of the current setpoint: 50 A and −50 give 25 A |
| `OfflineVoltage`, `OfflineCurrent` | Output of the power supply in the offline state, when its yellow light flashes. See "The power module" below for what that state is on a Huawei module |
| `MaxCurrentSingle` | Limit for one power module; the total limit is multiplied by the number of modules |

### The power module

`PowerModuleType = 0` names a Huawei R48 rectifier ◻. The controller board that speaks BLE drives
the module over CAN, and the module's own behaviour explains some of the settings. The following is
documented by a third party for a stock Huawei R4850G2 and has not been checked on this charger:

- The module keeps two sets of output settings. **Online** values apply while it receives valid CAN
  messages; they are volatile. **Offline** values are stored in the module and apply at power-up
  and whenever CAN traffic stops.
- About 60 seconds after the last CAN message the module returns to its offline values and flashes
  its yellow indicator.
- The module reports input voltage, current, power and frequency, output voltage, current and
  power, efficiency, and the temperatures of its input and output stages: the same quantities as
  `VALUES`.

So `OfflineVoltage` and `OfflineCurrent` are most likely what the controller stores into the module
as its fallback, used when the controller stops talking to it. The stock module's output range
(41.5–58.5 V) does not apply here: this unit charges at 126–151 V and reports a 178 V limit, so its
module is not stock.

### Code values ◻

| Field | Values |
|---|---|
| `ControlOptions` | `0` encoder forward, `1` encoder reverse, `2` disabled, `3` button forward, `4` button reverse |
| `PowerModuleType` | `0` Huawei R48, `1` Inkerui, `2` ZTE ZTER4875F1, `3` AMS-48XXXX |
| `ExtensionInterface` | `0` none, `1` RS485-DJ, `2` CAN-AE8 |
| `MultiUnitCurrentMode` | `0` smart, `1` equal |
| `LcdType` | `0` 1.69″, `1` / `2` 4.3″, `3` 2.4″, `4` ❓ |

## 8. Ids that are not CONFIG fields

| Id | Action | Value | Confidence |
|---|---|---|---|
| `0x0C` | Output on/off. State is reported in `VALUES.OutputOn` | **`0` = on** (output closed), **`1` = off** (output open) | ✅ ☑ |
| `0x13` | Clear session counters | always `0` | ✅ |
| `0x24` | Reboot the charger | always `0` | ◻ |

### Output switch (`0x0C`)

| Frame | Effect |
|---|---|
| `06 0C 00 00 00 00 0C` | Output **on** ✅ |
| `06 0C 01 00 00 00 0D` | Output **off** ✅ |

After switching off without a load, the reported output voltage decays slowly. Use
`VALUES.OutputOn`, not the voltage, as the state. ✅

The Roger Charger app labels the button that switches the output **on** `OPEN OUTPUT`, and the one that
switches it off `CLOSE OUTPUT`: the opposite of the electrical sense of the words. ◻

The same app waits for an acknowledgement with id `0x0B` after sending `0x0C`, and its simulator names
`0x0B` "Toggle Output". On `tps_2.2.4`, `0x0C` is acknowledged with its own id, and `0x0B` is a separate
write with its own acknowledgement. ✅

### Clear counters (`0x13`)

Resets `ChargedAmpHours` and `ChargedWattHours`. It is not an "apply settings" command.

```
06 13 00 00 00 00 13    ->    03 13 01 14
```

Live test during continuous charging at about 148 V and 3 A: ✅

| Moment | Ah | Wh |
|---|---:|---:|
| Before | 0.702 | 104.17 |
| 5 s after the command | 0.004 | 0.61 |
| 15 s after the command | 0.012 | 1.84 |

Charging was not interrupted. The effect is **delayed**: a read 1–2 s after the acknowledgement
still returns the old values; the reset is visible within 5 s. The single-byte form `03 13 00 13`
is untested ❓.

### Reboot (`0x24`)

The vendor app sends it only from a "settings saved, reboot?" dialog after hardware-related
settings (`0x19`, `0x25`, `0x2A`, `0x2B`, `0x2E`, `0x30`). Voltage and current setpoints do not
need it. ◻

### Unused ids

`0x18`, `0x1F`, `0x2C`, `0x2D` are not used by any call in the vendor app or in the Roger Charger
app. ❓

The vendor app uses two more ids only around a firmware update ◻ (✅ where marked):

| Id | Use |
|---|---|
| `0x1D` | Read the board (hardware) version as text, request `02 1D 1D`; the answer has the layout of the firmware version answer. `tps_2.2.4` answers `hwcdq_tps_1.1.2` ✅ |
| `0x28` | Erase the stored data after a firmware of another type was installed. **Never send** |

## 9. VALUES telemetry

Response to `02 06 06`: `LEN = 0x30`, body 46 bytes, frame 49 bytes. Layout ✅.

| Body | Frame | Type | Name | Unit | Notes |
|---:|---:|---|---|---|---|
| 0 | 2 | float32 | `InputVoltage` | V | Mains input |
| 4 | 6 | float32 | `InputCurrent` | A | Mains input |
| 8 | 10 | float32 | `InputFrequency` | Hz | |
| 12 | 14 | float32 | `Temperature` | °C | **Primary** sensor |
| 16 | 18 | float32 | `Temperature1` | °C | Additional sensor ("Temp1" in the vendor UI) |
| 20 | 22 | float32 | `OutputVoltage` | V | Measured |
| 24 | 26 | float32 | `OutputCurrent` | A | Measured |
| 28 | 30 | float32 | `CurrentControlPercent` | % | Current regulation point |
| 32 | 34 | float32 | `Efficiency` | % | 0 when no current flows |
| 36 | 38 | uint8 | `OutputOn` | flag | **`0` = on**, **`1` = off** |
| 37 | 39 | float32 | `ChargedAmpHours` | Ah | Session counter |
| 41 | 43 | float32 | `ChargedWattHours` | Wh | Session counter |
| 45 | 47 | uint8 | `ModuleCount` | — | Number of power modules |

Power is not transmitted. Both apps compute it as `voltage × current` for input and output.

The Roger Charger app reads the same fields at the same offsets, except `ModuleCount`, which it ignores. ◻

### Example frame ✅

```
30 06 00 B0 67 43 9D AD 66 3E 00 E1 47 42 00 80 C3 41 00 00 C8 41 DA F0 15 43
00 80 9A 3E FB 8B F3 41 00 A8 AC 42 00 52 74 01 40 C5 EE 96 43 01 A3
```

`LEN = 0x30` gives 49 bytes, `CMD = 0x06`, body 46 bytes, and `(0x06 + sum(body)) & 0xFF = 0xA3`
equals the last byte.

| Field | Value | Field | Value |
|---|---:|---|---:|
| `InputVoltage` | 231.688 V | `OutputCurrent` | 0.302 A |
| `InputCurrent` | 0.225 A | `CurrentControlPercent` | 30.443 % |
| `InputFrequency` | 49.970 Hz | `Efficiency` | 86.328 % |
| `Temperature` | 24.438 °C | `OutputOn` | 0 (on) |
| `Temperature1` | 25.000 °C | `ChargedAmpHours` | 2.023 Ah |
| `OutputVoltage` | 149.941 V | `ChargedWattHours` | 301.865 Wh |
| | | `ModuleCount` | 1 |

## 10. Password

The project unit answers `get_config` and `get_values` without logging in. ✅ Treat the rest of
this section mainly as a warning.

| Item | Detail | Confidence |
|---|---|---|
| `check_pass` body | 32 ASCII characters of `MD5(password)` in **uppercase** hex, then `00` (33 bytes, `LEN = 0x23`) | ✅ ☑ |
| `check_pass` response | `03 02 01 03` accepted, `03 02 00 02` rejected | accepted ✅ ☑, rejected ☑ |
| `change_pass` body | Two 36-byte fields, old then new: 32 hex characters + 4 × `00` | ☑ |
| No password set | Represented by the empty string: `check_pass` with `MD5("")` is accepted by the project unit | ✅ |
| Default password | The Roger Charger app treats the empty string as the default password | ◻ |
| Removing the password | `change_pass` with an empty new password; a non-empty one must have at least 4 characters in the Roger Charger app | ◻ |
| Storage | The charger stores and compares the MD5 hash; the clear-text password is not sent | ☑ |

> **A rejected password locks the session:** after status `00` the charger ignores every command
> until the client reconnects. ☑

The Roger Charger app does not follow this: after a rejection it tries the next password on the same
connection. No capture shows whether any firmware accepts that, so a client should reconnect first. ❓

- The hash is replayable: anyone who sniffs `check_pass` can log in. Do not publish captures that
  contain it.
- The vendor app's code produces lowercase hex; the firmware expects uppercase. ◻ ☑ The Roger Charger
  app sends uppercase. ◻
- On the project unit, flag writes sent on a new connection before `check_pass` were acknowledged
  as accepted. ✅ Whether a set password blocks writes is untested ❓.
- Whether every unit leaves the factory without a password is unknown ❓.

## 11. Firmware update

**Do not send anything from this path.** It is listed only so that clients avoid it. ◻

| Item | Detail |
|---|---|
| Start command | `CMD 0x00`, followed by image chunks |
| Integrity | CRC-32, `Crc32Xz` variant, init `0xFFFFFFFF` |
| Status | Expected with `CMD 0x02` |

Never send raw or experimental frames with `CMD 0x00`: a partial update may leave the charger
unusable.

After `CMD 0x00` the charger takes raw 1024-byte chunks, each followed by its own CRC-32, with none
of the usual framing ◻. A client that has started this exchange by mistake has no frame boundary to
recover on: one more reason never to send `0x00`. The app finishes with a reboot (`0x24`) and,
when the firmware type changed, erases the stored data first (`0x28`).

The vendor app gets images from the vendor's server, keyed by the firmware string, the board
version (`0x1D`) and the serial number (`0x04`) ◻. The image is not readable as published: its
bytes are statistically random, so it is encrypted or compressed and only the charger can unpack
it (checked on the published `tps_2.5.0` image).

## 12. Safety

### Never write from a general-purpose integration

| Ids | Fields | Risk |
|---|---|---|
| `0x0D`–`0x10` | Voltage and current calibrations | The charger misreports and misregulates its output |
| `0x11`, `0x12`, `0x29` | `MaxVoltage`, `MaxCurrentSingle`, `MaxPower` | Removes the protection limits of this particular hardware |
| `0x16` | `FactoryParameters` | Unlocks factory settings |
| `0x2B`, `0x2E`, `0x30` | Power module type, extension interface, display type | Configuration no longer matches the hardware |
| `0x00` | Firmware update | Bricked device |
| `0x28` | Erase stored data | Settings and calibrations are lost |
| `0x03` | `change_pass` | Lockout |
| `0x09`, `0x0A` | `OfflineVoltage`, `OfflineCurrent` | Sets an output that applies outside normal control |
| Unused ids | Purpose unknown | Unpredictable |

Units may be hardware-modified to a narrower range than the module's nominal one. Before any
experiment with settings, save the raw `CONFIG` frame.

### Limits applied by the Roger Charger app ◻

The app checks values only in its own dialogs and never reads `MaxVoltage`, `MaxCurrentSingle` or
`MaxPower`. Its ranges are far wider than a particular battery or charger allows: do not reuse them.

| Input | Range |
|---|---|
| Voltage setpoint | 45–300 V |
| Current setpoint | 0–30 A |
| Preset voltage / current | 50–300 V / 0–30 A |

It has no factory mode. All its controls are locked until a password, possibly the empty one, is
accepted. It can write the voltage calibrations (`0x0D`, `0x0E`) after a typed confirmation; this must
not be copied into a client.

### `get_sn` id collision

The vendor app's code assigns `get_sn` the code `0x07`, which is the **output voltage write id**:
with an empty body it would mean "read serial", with a body "set voltage". ◻ Live units answer
`get_sn` on `0x04`. ✅ A client does not need the serial number for control; never build a serial
request from `0x07`.

### Client-side rules

- Whitelist the ids the client is able to write.
- Clamp setpoints to `MaxVoltage` and `MaxCurrentSingle` read from `CONFIG`, and to the limits of
  the battery being charged. The charger's limits say nothing about the battery.
- Remember the inverted polarity of `0x0C` and `OutputOn`.
- Verify `LEN` and `CHK` of every incoming frame and discard bad frames.

## 13. Recommended polling scheme

| Step | Action |
|---|---|
| Connect | Subscribe to `FFE2`; clear the receive buffer |
| Login | Send `check_pass` only if the user configured a password |
| Identify | `get_fw_ver` once |
| Initial state | `get_config`, then `get_values` |
| Telemetry | `get_values` about every 1 s (also keeps the link alive) |
| Settings | `get_config` about every 5 s, to catch changes made on the device itself |
| Write | One request at a time; wait for the acknowledgement with the same id |
| After accepted write | Re-read `get_config` (or `get_values` for `0x0C`) and publish the confirmed state |
| After `0x13` | Wait at least 5 s before trusting the counters |
| Write rejected (`00`) | Do not retry automatically; re-read `get_config`, restore the shown value, report the error |
| Password rejected | Disconnect; do not retry with the same password |
| No responses | Drop the link and reconnect |

### Session of the Roger Charger app ◻

| Step | Behaviour |
|---|---|
| Scan | By service UUID `FFE1`, no name filter |
| Connect | MTU 256, service discovery, indications on `FFE2` |
| Login | Always sent, 200 ms after the link is ready. Order: password typed by the user, empty password, saved password. Each waits up to 5 s and is repeated twice on timeout |
| Polling | One request per second: one `get_config`, then three `get_values`, repeated. `get_fw_ver` and `get_sn` are never sent |
| Queue | One request at a time, 2 s timeout, no retransmission |
| Setpoint write | Write, wait for the acknowledgement, pause 100 ms, `get_config` |
| Output switch | Sent from the head of the queue. Only if an acknowledgement with id `0x0B` arrives: `get_values`, and after switching on, the voltage and current setpoints are written again. With the acknowledgement `0x0C` this step times out, although the output has switched |
| Link loss | No valid response for 5 s, or a disconnect: scan for the same address for 5 s, pause 3 s, repeat |

### Voltage presets and state of charge ◻

The protocol carries no battery type, cell count or state of charge. The Roger Charger app keeps these on
the phone; a preset only writes the voltage setpoint and, if given, the current setpoint 500 ms later.

| Preset | Cells in series (4.2 V each) |
|---:|---:|
| 100.8 V | 24 |
| 126.0 V | 30 |
| 134.4 V | 32 |
| 151.2 V | 36 |
| 168.0 V | 40 |
| 176.4 V | 42 |
| 210.0 V | 50 |

It estimates the charge level from `VALUES.OutputVoltage` divided by the cell count, linearly between
these points:

| V per cell | 3.50 | 3.70 | 3.88 | 3.95 | 4.05 | 4.20 |
|---|---:|---:|---:|---:|---:|---:|
| % | 0 | 20 | 70 | 80 | 90 | 100 |

Without a cell count it shows output voltage as a percentage of the setpoint. Both are rough: under
charge the output voltage is above the resting battery voltage, and with the output off it does not
describe the battery at all. The app shows "charging" when the output current is above 0.1 A.

## 14. Open questions

| # | Question |
|---:|---|
| 1 | Does the charger accept requests written to `FFE2`, and Write With Response on either characteristic? |
| 2 | Are single-byte flag writes (`03 id vv CHK`), the uint16 form and the variable-length string form accepted? |
| 3 | Is an out-of-range setpoint rejected, clamped or accepted? |
| 4 | Does the offline state that uses `OfflineVoltage` and `OfflineCurrent` start 60 s after the controller stops driving the module, as on a stock Huawei module? When does the controller stop? |
| 5 | What is `LcdType = 4`? |
| 6 | Does `0x13` reset anything besides the two session counters? What is its exact delay? |
| 7 | Do the counters reset on power cycle or at the start of a new charge? |
| 8 | Does `AutoStop` wait 5 minutes on `tps_2.2.4`, and what does it change in `VALUES.OutputOn`? |
| 9 | Are negative `SecondaryVoltage` and `SecondaryCurrent` values accepted? |
| 10 | Exact idle timeout on `tps_2.2.4` |
| 11 | With a password set, are reads and writes refused before login? Can a second password be tried without reconnecting? |
| 12 | Are two simultaneous BLE clients possible? |

## 15. Sources

| Source | Provides |
|---|---|
| [dimaaannn/wheelcharge](https://github.com/dimaaannn/wheelcharge): `docs/PROTOCOL.md`, `docs/FIELD-MAP-CONFIG.md`, `docs/FIELD-MAP-VALUES.md`, `docs/API-SPLIT.md` | Field map and ids from disassembly of the vendor app; live capture on `tps_2.0.1` (`PROTOCOL.md` §9) |
| Project BLE captures and live tests | Advertisement, characteristic properties, framing, responses, `CONFIG` and `VALUES` layouts, writes on `tps_2.2.4` |
| Decompiled vendor Android app | Command names, firmware update path, field meanings, help texts of the settings |
| Vendor site [niub.cc](https://niub.cc/), linked by the QR code on the charger's screen | The controller is sold as the "HW48 series Bluetooth control board" for Huawei 4850 and 4875 modules; it has inputs for an external temperature sensor and a fan. No manual for the settings and no firmware downloads |
| [craigpeacock/Huawei_R4850G2_CAN](https://github.com/craigpeacock/Huawei_R4850G2_CAN) and its author's [review of the R4850G2](https://www.beyondlogic.org/review-huawei-r4850g2-power-supply-53-5vdc-3kw/) | CAN side of the Huawei power module: online and offline settings, the 60 s timeout, reported quantities |
| Decompiled Roger Charger app 1.0.2 (Android) | Independent confirmation of framing, checksum, `VALUES` offsets and ids `0x02`, `0x03`, `0x05`–`0x08`, `0x0C`–`0x0E`, `0x1E`; default password, name write form, session sequence, presets |
