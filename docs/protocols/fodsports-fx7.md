# Fodsports FX7 intercom headset: Bluetooth protocol

The FX7 is a helmet intercom with music, phone, FM radio and a rider-to-rider mesh. It is controlled over
Qualcomm GAIA V1/V2 with a layer of Fodsports-specific commands on top. This document describes what the
headset does on the wire. The experiments behind it are in the
[research log (Russian)](../research/fodsports-fx7-log.ru.md).

## 1. Scope and tested hardware

| Item | Value |
|---|---|
| Model | Fodsports FX7, product ID `0x0205` (517) |
| Hardware / firmware | v3.0 / v1.4.0, as shown by the vendor app |
| GAIA | protocol 1, API 2.5 (`GET_API_VERSION` returns `01 02 05`) |
| Bluetooth chip | reports itself over USB as `QCC3024` |
| Units | three; full read-outs compared on two, with identical version data |

The vendor release notes also mention an FX7 V2.0. Older revisions have not been tested.
All addresses here are placeholders. `10:90:41` is the manufacturer prefix of the public addresses.

## 2. Confidence legend

| Mark | Meaning |
|---|---|
| ✅ | verified on this project's own hardware |
| ◻ | derived from decompiled vendor app code only |
| ✖ | the command exists in the app, but the FX7 rejects it or it has no effect |
| ❓ | unknown |

A mark on a section heading applies to the whole section unless a row says otherwise.

## 3. What works without pairing ✅

An ESP32-C6, S3 or C3 can get exactly three things from an FX7: **battery level** from the standard Battery
Service, and **presence** and **RSSI** from advertisements.

| Capability | Unpaired BLE client | Client paired over classic Bluetooth |
|---|---|---|
| Advertisements: name, address, RSSI | yes | yes |
| Battery Service `2A19`, read and notify | yes, until the link drops | yes |
| Subscribe to the GAIA response characteristic | yes, but no data without commands | yes |
| GAIA commands and event registration | no | yes |
| Long-lived connection | no, dropped after about 11 s | yes, sessions of about an hour observed |

Why:

1. **GAIA writes need an encrypted, authenticated link.** Otherwise the write fails with ATT error `0x0F`
   (Insufficient Encryption) or `0x05` (Insufficient Authentication). Event registration is itself a GAIA
   write, so events are unavailable too.
2. **The headset refuses LE pairing.** An ESP32-C6 gets `auth fail 0x52`, SMP "pairing not supported".
3. **LE keys come only from classic pairing**, through cross-transport key derivation (CTKD). After pairing
   over classic Bluetooth, GAIA writes start working at once, without reconnecting.
4. **ESP32-C6, S3 and C3 have no classic Bluetooth**, so they cannot obtain those keys.
5. **An unencrypted LE link is dropped by the headset after about 11 s** (HCI reason `0x13`, remote user
   terminated connection). The battery notification arrives before the drop.

**Everything below about GAIA is reference material for clients that can pair, such as phones and
computers.** None of it can be used from an unpaired ESP32.

## 4. Advertising ✅

| Property | Value |
|---|---|
| Name | `FODSPORTS FX7`, identical on every unit; only the address tells them apart |
| Address | public, the same as the unit's classic Bluetooth address |
| Advertised services | `180F` (Battery Service) only |
| Manufacturer and service data | none, in pairing mode too |

- GAIA and Fast Pair exist in GATT but are **not advertised**. A scan filtered by the GAIA UUID never finds
  the headset.
- The *intercom* address (section 8, event 13) is a different one and cannot be used to connect.

Advertising is not continuous. One full power cycle, with nothing connected:

| Time after power-on | Behaviour |
|---|---|
| 0–30 s | dense, one packet every 0.3–1 s |
| 30–70 s | a 16 s gap, then sparse packets |
| after about 70 s | silent for the remaining 84 s of the observation |
| later | occasional bursts; one 30 s window had 17 s of silence, then 9 packets about 1.3 s apart |
| in pairing mode | dense and continuous |

## 5. GATT services

| Service | Characteristic | Properties | Security |
|---|---|---|---|
| Battery `180F` | `2A19` | read, notify | none ✅ |
| GAIA `00001100-d102-11e1-9b23-00025b00a5a5` | `00001101-…` command | write **with response** only | encrypted and authenticated ✅ |
| | `00001102-…` response and events | read, notify | subscribing needs none ✅; reads return nothing |
| | `00001103-…` data (RWCP, firmware upgrade) | read, write without response, notify | ❓ do not use |
| Google Fast Pair `FE2C` | 16-bit `1234`, `1235`, `1236` | write; the first two also indicate | ❓ |

Over classic Bluetooth the vendor app also supports GAIA over RFCOMM
(`00001107-D102-11E1-9B23-00025B00A5A5`) and the Serial Port Profile; neither was exercised here ◻.

## 6. Frames

### Format ✅

Over GATT a frame has no start byte, length or checksum:

```
[0..1]  vendor ID, big-endian    00 0A
[2..3]  command ID, big-endian   bit 15 set = response
[4..]   payload, at most MTU − 7 bytes
```

Over RFCOMM the frame is wrapped in `FF | version | flags | length | …`, with an optional checksum
(flag 1) and extended length (flag 2) ◻.

### Responses ✅

A response arrives on `1102` with the command ID plus `0x8000`. Its first payload byte is the status:
0 SUCCESS, 1 COMMAND_NOT_SUPPORTED, 2 NOT_AUTHENTICATED, 3 INSUFFICIENT_RESOURCES, 4 AUTHENTICATING,
5 INVALID_PARAMETER, 6 INCORRECT_STATE, 7 IN_PROGRESS. Seen on the FX7: 0, 1, 5 and 6. Battery level:

```
→ 00 0A 03 02
← 00 0A 83 02 00 64        SUCCESS, 100 %
```

In the tables below, "reply" means the data after the status byte.

### Notifications ✅

| Command | ID | Payload |
|---|---|---|
| REGISTER_NOTIFICATION | `0x4001` | `[event]` |
| CANCEL_NOTIFICATION | `0x4002` | `[event]` |
| GET_NOTIFICATION | `0x4081` | `[event]` → `[event, registered 0/1]` |
| EVENT_NOTIFICATION, incoming | `0x4003` | `[event, data…]` |

- Registrations last for one connection. Repeat them after every reconnect.
- Registering makes the headset send the current state. This is the only way to **read** the intercom state;
  there is no getter.
- Accepted events: 8, **9, 11, 13, 14**, 16, 18, **20**; the useful ones are in bold. All others in 1–40 return INVALID_PARAMETER.
- Event 7 (FM) is rejected too, yet it **still arrives** on its own.
- `0x4081` knows only the stock GAIA events 8, 9, 11, 16 and 18. For 13, 14 and 20 it returns
  INVALID_PARAMETER.

## 7. Commands

### Basic

| Command | ID | Payload → reply | Status |
|---|---|---|---|
| GET_API_VERSION | `0x0300` | → `01 02 05`: protocol, then product ID `0x0205` | ✅ |
| GET_RSSI | `0x0301` | → signed byte, dBm | ✅ |
| GET_CURRENT_BATTERY_LEVEL | `0x0302` | → one byte, percent | ✅ |
| GET_MODULE_ID | `0x0303` | → eight zero bytes | ✅ |
| GET_APPLICATION_VERSION | `0x0304` | → 16 bytes, see below | ✅ |
| GET_SUB_CHIP_APPLICATION_VERSION, GET_BATCH_NO | `0x0305`, `0x0308` | COMMAND_NOT_SUPPORTED | ✖ |
| GET_PEER_ADDRESS | `0x030A` | `[index]` → `[index, address ×6]` | ✅ |

`0x030A` needs the index byte and stays silent without it. Index `00` returns the headset's own public
address, index `01` its own **intercom** address:

```
→ 00 0A 03 0A 00     ← 00 0A 83 0A 00 00 AA BB CC DD EE 01
→ 00 0A 03 0A 01     ← 00 0A 83 0A 00 01 AA FC CC DD EE A1
```

`0x0304` returns `00 01 AC 02 02 05 03 00 01 04 00 00 00 00 00 01`: bytes 4–5 are the product ID, byte 6 the
hardware version (3), bytes 8–10 the firmware (1.4.0). The split is inferred from one model and matches what
the vendor app shows.

The product ID identifies the model. Other values, from the app ◻: M1S Pro `0x0101`, Syner Echo `0x0108`,
FX8 Pro `0x0201`, FX-S `0x0206`, SHX8 `0x0301`, FX60C `0x0302`, FX8 Air `0x0303`, T5 `0x0401`, T6 `0x0402`.

### Device state and calls

| Command | ID | Payload → reply | Status |
|---|---|---|---|
| ENTER_BT_PAIRING_MODE | `0x021D` | none | ✅ |
| CANCEL_BT_PAIRING_MODE | `0x029D` | none; see section 9 for the reply ID | ✅ |
| AV_REMOTE_CONTROL | `0x021F` | AVRCP code: `44` play, `4B` next, `4C` previous | ✅ |
| START_VOICE_CONTROL | `0x0230` | none; the reply carries ID `0x0208` | ✅ |
| SET / GET auto-answer | `0x0122` / `0x01A2` | `[0/1]`; named VOICE_RECOGNITION_PHRASE in the SDK | ✅ |
| Session flag, set / get | `0x022E` / `0x02AE` | `[0/1]`; the vendor app sets it on connect, reset on reconnect | ✅ purpose ❓ |
| MUSIC_SHARING, LAST_NUMBER_REDIAL, AUX_CONTROL | `0x0232`, `0x0233`, `0x0235` | one byte | ◻ |

For `0x021F` and `0x0230` the evidence is a SUCCESS reply to the vendor app. No event confirms the effect.

### Intercom

| Command | ID | Payload | Status |
|---|---|---|---|
| INTERCOM_SET_MODE: off | `0x0105` | `00` | ✅ event 20 follows if the intercom was on |
| INTERCOM_SET_MODE: Bluetooth / mesh | `0x0105` | `20` / `28` | ✖ SUCCESS, no effect |
| INTERCOM_SET_MODE: cancel pairing | `0x0105` | `10` | ◻ |
| INTERCOM_CONTROL: mute / unmute mic | `0x0258` | `04` / `14` | ✅ the headset beeps, no event |
| INTERCOM_CONTROL: set volume | `0x0258` | `05 vv` | ✖ SUCCESS, no effect |
| INTERCOM_CONTROL: search / pairing | `0x0258` | `21` / `22` | ✖ SUCCESS, no state change seen |

There is no working command to turn the intercom **on** or change its mode or volume. The rider does that
with the button and the wheel.

`0x0258` returns SUCCESS for **any** subcommand, including invented ones, so its status proves nothing.
Other subcommands known from the app ◻: `00` + address CUT_OFF, `23` + address LINK_TO, `2F` CANCEL,
`31` FRIEND_MODE, `32` FRIEND_PAIRED, `33` SAVED_FRIEND_MODE, `35` DATING_FRIEND_MODE,
`36` TWO_RIDER_PAIRING_MODE, `37` TWO_RIDER_MODE, `38` CLEAR_TWO_PAIRED_DATA,
`39` OTHER_BRAND_PAIRING_MODE, `3A` OTHER_BRAND_MODE.

### FM radio

All use FM_CONTROL, `0x0208`. State comes back in event 7.

| Action | Payload | Status |
|---|---|---|
| On / off | `20` / `10` | ✅ |
| Set frequency | `03 hi lo`, MHz × 100, big-endian (`29 CC` = 107.00) | ✅ |
| Set volume, 0–15 | `05 vv`; only takes effect while the radio is on | ✅ |
| Seek | one-byte command, codes not recorded | ◻ |

### Volumes, language and prompts

| Setting | Set | Get | Values | Status |
|---|---|---|---|---|
| Prompt volume | `0x028F` | `0x028E` | 0–15 | ✅ |
| Prompt language | `0x0212` | `0x0292` | see below | ✅ |
| Wheel direction ("mounting side") | `0x0205` | `0x0285` | 0 left, 1 right (reversed) | ✅ |
| Voice prompts | `0x020A` | `0x028A` | 0/1 | get ✅, set ◻ |
| Three volumes at once | ❓ | `0x0183` | `[prompts, ❓, ❓]` | ✅ first byte only |
| Voice environment control | `0x0206` | `0x0286` | 0/1 | get ✖ not supported, set ◻ |
| CHANGE_AUDIO_PROMPT_LANGUAGE, SET_DEVICE_VOLUME_DATA | `0x020B`, `0x0238` | — | ❓ | ◻ |

Languages: 0 English, 1 Japanese, 2 Russian, 3 French, 4 German, 5 Italian, 6 Portuguese, 7 Spanish.
Codes 0, 2 and 7 are confirmed on hardware; the rest follow the order of the app's list.
Music volume is not visible in the protocol at all.

### Lighting and emergency contacts ✖

The app supports both; the FX7 has neither. Lighting commands `0x0291`, `0x0293`, `0x0297` and `0x029E`
return COMMAND_NOT_SUPPORTED, as does `GET_EMERGENCY_CONTACT` (`0x023A 00`). Not tried ◻: lighting data
`0x029F`; contacts add `0x0239`, delete `0x023C`, list `0x023E`, clear `0x023F`, call `0x0240`.

### Equalizer

| Command | ID | Payload → reply | Status |
|---|---|---|---|
| SET / GET_USER_EQ_CONTROL | `0x0220` / `0x02A0` | `[0/1]` enhancement off / on | ✅ |
| SET / GET_EQ_CONTROL | `0x0214` / `0x0294` | `[0]` bass, `[1]` mid, `[2]` treble | ✅ |
| SET / GET_BASS_BOOST_CONTROL | `0x0215` / `0x0295` | `[0/1]` | ✅ audible effect not checked |
| Separate sound path in the app | `0x0216` | `[1]` | ◻ |
| GET_USER_EQ_ENABLED, GET_USER_CUSTOM_EQ | `0x021C`, `0x023D` | COMMAND_NOT_SUPPORTED | ✖ |
| EQ band groups | `0x029A`, `0x029B` | INCORRECT_STATE | ✖ |
| SWITCH_EQ, SET_USER_EQ_GROUP_DATA, SET_USER_EQ_ENABLED | `0x0217`, `0x021B`, `0x023B` | ❓ | ◻ |

To choose a profile, send `0x0220 01` and then `0x0214 N`; the headset announces it by voice. Codes 3–5 are
accepted but change nothing. For unmodified sound send `0x0220 00`. The app's own profile names are shifted
by one against what the headset announces.

### Others

Readable, but not used by the vendor app unless noted:

| ID | Reply | Status |
|---|---|---|
| `0x0282`, `0x0284`, `0x0287` | `00`, `01`, `01`; constant across two units and all app settings | ❓ |
| `0x0296` | `00`; the app reads it on the equalizer screen, possibly the getter of `0x0216` | ❓ |
| `0x0189 [i]` | table of 16-bit system parameters, probably timers | ✅ meaning ❓ |
| `0x018A [i]` | linked list of 16 levels | ✅ meaning ❓ |
| `0x018B [i]` | 19 signed values, probably decibels | ✅ meaning ❓ |
| `0x0181`, `0x0182`, `0x0186`, `0x018E` | always INVALID_PARAMETER | ❓ |

The table contents are in the research log. The matching setters must not be probed; see section 10.

## 8. Events

Offsets are within the event data, after the event number. For example `00 0A 40 03 0B 40 7A` is event 11
with data `40 7A`.

**Event 7, FM_CHANGED** ✅ `[0]` 1 = on, `[1]` volume 0–15, `[2..3]` frequency, MHz × 100, big-endian. While
seeking, one event arrives per 0.05 MHz step.

**Event 9, CHARGER_CONNECTION** `[0]` 0 = not connected ✅; non-zero is taken as connected ◻.

**Event 13, INTERCOM_CHANGED** ✅ has two forms:

- One byte: intercom volume 0–15. `20` and `28` mean Bluetooth and mesh in the app ◻.
- Seven bytes: `[0]` 0 = peer connected, 1 = peer disconnected; `[1..6]` = peer's intercom address, in
  printing order.

```
00 AA B1 CC DD EE A1     peer connected
01 AA B2 CC DD EE A1     the same peer disconnected
```

The **second address byte varies** for the same headset. Compare the other five. It is not the
headset's public address, but a headset reports its own intercom address through `0x030A 01`.

**Event 14, DEVICE_STATE:** `[0]` is the state:

| Value | State | Value | State |
|---|---|---|---|
| `00` | unknown ◻ | `22` | FM seeking down ◻ |
| `01` | idle ✅ | `40` | intercom call ✅ |
| `02` | music ✅ | `41` | intercom searching ◻ |
| `03` | music sharing, `[1]` = flag ◻ | `42` | intercom pairing ◻ |
| `20` | FM selected ✅ | `50` | volume setting ◻ |
| `21` | FM seeking up ◻ | `51` | status, `[1]` = value ◻ |

`20` stays after the radio is switched off. Pausing music sends no event 14. For `50`, bytes `[1..6]` are
the primary phone, secondary phone, navigator, headset, prompt and intercom volumes.

**Event 20, INTERCOM_EXT_STATUS** ✅

| Byte | Meaning |
|---|---|
| `[0]` | 0 off, 1 connecting, 2 on; stays 2 after the peer leaves |
| `[1]` | type: 0 two riders, 1 closed group, 2 open mesh; always 2 and meaningless when `[0]` is 0 |
| `[2]` | participants, **including this headset**: 1 = alone in a mesh, 0 = no partner in two-rider mode |

Two-rider mode sends no event 13, so the peer's address is unknown there. Event 20 often arrives twice.

**Event 11, USER_ACTION** ✅ is not used by the vendor app. `[0]` is always `40`, `[1]` is the code:

| Code | Action | Code | Action |
|---|---|---|---|
| `74` / `75` | power button down / up | `03` | entered Bluetooth pairing (long wheel press) |
| `7C` | power button, single press | `FE` | left Bluetooth pairing (long wheel press) |
| `0C` | power button, triple press: mic toggle | `2B` | repeats every 3 s or so while pairing |
| `78` / `79` | radio on / off | `04` | voice assistant (double wheel press) |
| `7A` / `7B` | wheel flick: next / previous track | `45` | music paused |
| `18` | wheel press | `9E` / `9F` | enhancement on / off |
| `0D` / `0E` | wheel volume step up / down | `35` / `36` | bass boost on / off |
| `55` | seen once after radio on ❓ | | |

Codes describe the **result**, not the gesture, and the same codes follow GAIA commands: `0x0208`, `0x0215`
and `0x0220` all trigger them. The small pairing button produces no event 11.

**Event 8, BATTERY_CHARGED** ❓ can be registered but has never been seen. **Events 16 (DFU_STATE) and 18
(VMU_PACKET)** belong to firmware upgrade; do not register for them.

## 9. Quirks

- **SUCCESS means parsed, not executed.** Read the setting back or wait for an event.
- **Not every command triggers an event.** Radio on/off and tuning, equalizer switches and intercom off do;
  microphone, FM volume and prompt volume do not.
- **Replies may carry another command ID.** `0x029D` outside pairing mode is answered as `0x021D` with
  INCORRECT_STATE, and `0x0230` is answered as `0x0208`. Do not match replies by ID alone.
- **Volumes are 0–15, and 15 is a volume.** The Qualcomm SDK misreads an intercom volume of 15 as STOPPED,
  and the vendor app divides intercom volume by 16, so its slider stops at 93 %.
- **FM volume is unreliable around on/off.** Event 7 may report 15 at that moment; the real value follows.
  After power-on the volume ramps up one step per second, with an event per step.
- **The wheel controls music while music plays**, even with the intercom on. Then only event 11 arrives;
  otherwise an intercom volume step gives events 11 and 13.
- **Stuck subscriptions.** If a client disappears without unsubscribing from `1102`, GAIA may answer
  Insufficient Resource (ATT `0x11`) even after a BLE reconnect, while Battery Service keeps working. The
  cure is a full disconnect at system level. Always unsubscribe before disconnecting.
- **Battery sources disagree.** Battery Service gave 99 % while `0x0302` gave 100 %. Pick one; Battery
  Service is the better choice.
- **GATT operations must be serialised.** The first write after connecting can take about 6 s. Timeouts of
  10 s for the first command and 3 s for the rest are reasonable.

## 10. Dangerous commands: never send

| Command | ID | Why |
|---|---|---|
| DEVICE_RESET | `0x0202` | factory reset by name; did nothing on the tested FX7, may act on other firmware |
| CLEAR_PAIRING | `0x0203` | erases the pairing list |
| SET_SLAVE_DFU_MODE; VM_UPGRADE_CONNECT, DISCONNECT, CONTROL | `0x0231`; `0x0640`, `0x0641`, `0x0642` | firmware upgrade, as are event 18 and characteristic `1103` |
| Undocumented setters | `0x0101`–`0x0103`, `0x0106`, `0x0109`–`0x010B`, `0x010E` | may overwrite system tables |
| Vendor HID interface over USB, any write | — | a headset switched off soon after such an experiment; cause not proven |

## 11. Recommended behaviour for an unpaired BLE central

Do not hold a connection. Poll briefly when the headset is known to be on the air:

1. Scan and match by address. Publish RSSI from advertisements.
2. If the headset was heard within the last minute and the last reading is old enough, connect.
3. Subscribe to `2A19` in service `180F` and wait for a value.
4. Disconnect as soon as it arrives. The headset would drop the link after about 11 s anyway.

Timings that work on an ESP32-C6 ✅: poll each headset at most every 5 min; give an attempt 45 s; after a
failure wait 60 s, counted from the start of the attempt; expire presence 10 min after the last
advertisement or reading.

- When presence expires, publish the battery as unknown. Presence is approximate: advertising has long gaps,
  so a headset that is on may be reported as absent.
- **Share one BLE client between all headsets.** Bluedroid allows eight GATT applications and uses two
  itself, and each ESPHome `ble_client` registers one. The seventh fails with status 133, and which device
  loses depends on registration order. A shared client serves one headset at a time and must be released on
  both success and timeout.

## 12. Open questions

- Can an ESP32 with classic Bluetooth (the original ESP32) pair with the FX7 and derive LE keys? Untested.
- What do the values and commands marked ❓ in section 7 mean?
- What does the varying second byte of the intercom address encode?
- When does event 8 fire, and what values does event 9 take while charging?
- Do FX7 hardware V2.0 and other models behave the same way?

## 13. Sources

- Measurements on FX7 v3.0 headsets from Chrome (Web Bluetooth), CoreBluetooth and an ESP32-C6.
- An iPhone PacketLogger capture of the vendor app talking to an FX7.
- Static analysis of Fodsports Connect 1.2.5 for Android (`com.fodsports.connect`) and of the unencrypted
  JavaScript bundle of the iOS version 1.2.7.
- [Vendor app release notes](https://www.fodsports.com/fodsports-connect-app/).
