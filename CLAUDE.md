# CLAUDE.md

Guidance for AI coding agents working in this repository.

## What this project is

ESPHome external components and YAML packages that make one ESP32 a Bluetooth LE central for
electric unicycles, a fast charger and intercom headsets, and expose each of them to Home Assistant
as its own sub-device. Users list only the devices they own; one package entry per device.

## Layout

| Path | Contents |
|---|---|
| `components/euc_core/` | Shared parts: per-chip BLE limits, BLE client count check, entity registry helpers |
| `components/euc_leaperkim/` | Leaperkim (Veteran) and Nosfet wheels |
| `components/euc_inmotion/` | Inmotion V2 wheels |
| `components/hw_charger/` | HW Smart Charger |
| `components/fodsports_fx7/` | Fodsports FX7 headsets, one BLE client shared by all headsets |
| `packages/` | One package per device family, included once per device; FX7 also has a part included once for all headsets |
| `examples/` | Complete configurations and `find-mac.yaml` |
| `docs/protocols/` | Protocol references, English |
| `docs/guides/` | User guides, English (`name.md`) and Russian (`name.ru.md`) |
| `docs/research/` | Research logs, Russian |
| `tests/` | Host unit tests for protocol decoders, run on captured frames |
| `tools/` | Scripts that talk to real devices from a computer |

## Commands

```bash
esphome config examples/<file>.yaml     # validate a configuration; run after every YAML or schema change
esphome compile examples/<file>.yaml    # build firmware
esphome run examples/<file>.yaml        # build and flash
tests/run.sh                            # host tests of the protocol code
```

`examples/local-dev.yaml` builds the components from this checkout; the packages and the other
examples fetch them from GitHub.

Validation is cheap, compilation is slow and heats the machine: validate freely, compile once per
finished change.

## Architecture rules

- **A component owns its BLE link.** It is a `ble_client.BLEClientNode`: it discovers
  characteristics, subscribes, reassembles frames and writes commands in C++. No YAML lambdas feed
  bytes in or build packets.
- **A component creates its own entities** from a single registry (`ENTITIES`) in its
  `__init__.py`, built with the helpers in `euc_core`. Every entity can be renamed from user YAML or
  removed with `key: false`. Packages stay thin: sub-device, `ble_client`,
  the component, the `Connect` switch.
- **Protocol decoding is separate from ESPHome.** Decoders and frame builders live in each
  component's `protocol.h` / `protocol.cpp`: plain C++ with no ESP-IDF or ESPHome headers, so they
  compile and run in host tests.
- **Publish only what changed.** Devices send many frames per second; a component keeps the latest
  state and publishes changed values once per update interval.
- **What the device reports wins over configuration.** Model, cell count and limits are read from
  the device when the protocol provides them.
- **Unknown is not zero.** On disconnect, live values become unavailable; they are never published
  as `0` or `false`.
- **Sub-devices use `relation: via`**: a wheel is separate hardware reached through the ESP32.
- **Device and entity ids are public API.** Home Assistant unique ids and stored preferences derive
  from them; renaming one breaks users' history.
- **Stored values use `make_entity_preference`**, which keys storage by sub-device.

## Safety rules

These are not negotiable and apply to code, examples and documentation.

- Never implement or document as usable: firmware-update or bootloader entry, sensor calibration,
  charger calibration and hard-limit fields. Protocol references list them only as "never send".
- Settings that change how a wheel rides are not exposed as entities.
- A command known only from app decompilation is experimental until verified on real hardware: it
  is off by default and labelled as such. In a registry that is `default=False`: the entity exists
  only when the user's YAML asks for it.
- Build every outgoing frame from an explicit, named function per command. No generic
  "send opcode with value" entry point reachable from YAML.

## Protocol references

Each statement carries a confidence mark. These four mean the same in every reference; a reference
may define extra marks of its own in its legend section:

| Mark | Meaning |
|---|---|
| ✅ | verified on the project's own hardware |
| ☑ | verified by a third-party live capture |
| ◻ | derived from app decompilation or other open-source code, not live-verified |
| ❓ | unknown or disputed |

A reference describes the protocol as currently understood. It does not describe the implementation
or the history of how a fact was found. When code and reference disagree, fix whichever is wrong in
the same change.

## Privacy

Nothing that identifies a real device or person goes into the repository: no MAC addresses, serial
numbers, device names, CoreBluetooth UUIDs or people's names, including inside hex dumps and test
fixtures. Use placeholders such as `AA:BB:CC:DD:EE:01` and keep frames self-consistent after
replacing bytes. Decompiled application code is never copied in; facts are described in our own
words with the source named.

## Languages

- Code, comments, commit messages, protocol references: English.
- User guides and README: English and Russian, kept in step. Change both in the same commit.
- Research logs: Russian.

## Tests

Decoder tests run on frames captured from real devices, sanitized as described above. A frame built
from the protocol reference stands in only until a capture of that frame exists. Test protocol
logic: framing, checksums, field decoding, command encoding. A decoder change comes with a frame
that exercises it.
