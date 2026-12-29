# How to find a device's Bluetooth address

[Русская версия](find-mac-address.ru.md)

Every device in your configuration is identified by its Bluetooth address (MAC), written as six
pairs of hex digits: `A4:C1:38:12:34:56`. This guide shows four ways to find it. Use the first one
unless you have a reason not to: it needs nothing but the ESP32 you already have.

## Before you start

- **Disconnect the device from everything else.** A wheel, charger or headset that is connected
  to a phone app stops announcing itself and cannot be found. Close the manufacturer's app, or
  switch Bluetooth off on the phone for a few minutes.
- **Power the device on and keep it within a few metres.**
- **Know the name to look for:**

| Device | Name it announces |
|---|---|
| Leaperkim / Veteran wheel | `LK` followed by digits, for example `LK1234` |
| Nosfet wheel | `NF` followed by digits, for example `NF1234` |
| Inmotion V11 | starts with `V11` |
| HW Smart Charger | `HWCDQBLE…` from the factory, or the name you gave it in the app |
| Fodsports FX7 headset | `FODSPORTS FX7` |

**Fodsports headsets need extra care.** All units announce the same name, so switch on one headset
at a time. A headset announces itself for about a minute and a half after power-on and then goes
quiet, so start the scan first and switch the headset on second.

## Method 1: the ESP32 itself (recommended)

The repository contains a small firmware that scans for supported devices and prints their
addresses. It needs no Wi-Fi and no passwords.

1. Open [`examples/find-mac.yaml`](../../examples/find-mac.yaml) and set `variant` to your
   board's chip (`esp32`, `esp32c3`, `esp32c6`, `esp32s3`).
2. Connect the board over USB and run:

   ```bash
   esphome run examples/find-mac.yaml
   ```

3. Watch the log. Each supported device appears as one line:

   ```
   [I][find_mac]: Nosfet wheel  name="NF1234"  MAC=A4:C1:38:12:34:56  RSSI=-61 dBm
   ```

4. Copy the value after `MAC=` into your `secrets.yaml`.

`RSSI` is the signal strength: the closer to zero, the nearer the device. If two wheels of the
same brand are in range, move one away and see which line gets weaker.

## Method 2: Android phone

Android shows real addresses.

1. Install **nRF Connect for Mobile** (Nordic Semiconductor) from Google Play.
2. Open the **Scanner** tab and press **Scan**.
3. Find your device by name. The address is the line under the name.

## Method 3: Linux

```bash
bluetoothctl
scan on
```

Lines such as `[NEW] Device A4:C1:38:12:34:56 NF1234` appear as devices are found. Type `scan off`
and `exit` when done.

## Method 4: macOS

macOS hides Bluetooth addresses from applications: scanner apps show only a UUID that is valid on
your Mac alone. The address can still be recovered from the system log in two steps. This was
tested on macOS 26.

1. Find the UUID of your device by name:

   ```bash
   swift tools/macos-ble-scan.swift
   ```

   ```
   12345678-ABCD-1234-ABCD-123456789ABC  rssi=-64  name=NF1234
   ```

   The first run asks for Bluetooth access for your terminal. Allow it.

2. Search the system log for that UUID (replace `12345678` with the start of yours):

   ```bash
   log show --last 30m --predicate 'subsystem == "com.apple.bluetooth"' --info \
     | grep 12345678 | grep 'associated with device'
   ```

   ```
   Address "Public A4:C1:38:12:34:56" is already associated with device "12345678-ABCD-1234-ABCD-123456789ABC"
   ```

The line appears only after the Mac has tried to connect to the device. If nothing is found,
connect to the device once from any Bluetooth app on the Mac and repeat step 2.

## iPhone and iPad

iOS hides Bluetooth addresses in the same way as macOS, and offers no system log to recover them.
Use one of the methods above.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| The device never appears | It is connected to a phone app. Close the app or turn the phone's Bluetooth off, then power the device off and on. |
| A headset appears, then disappears | Expected: it announces itself only for a short time after power-on. The address you saw is correct. |
| The firmware works with the address for a while, then the device is never found again | Some devices use a changing random address. Run the scan again; if the address differs each time, open an issue and include the device model. |
| Several devices have the same name | Switch them on one at a time, or compare `RSSI` while moving one away. |
