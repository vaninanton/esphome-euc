# Installation

[Русская версия](installation.ru.md)

From an empty computer to devices in Home Assistant. Allow about half an hour, most of it the first
build.

You need an ESP32 board (ESP32, ESP32-C3, ESP32-C6 or ESP32-S3), a USB data cable and Home Assistant
on the same network.

## 1. Install ESPHome

On macOS, with [Homebrew](https://brew.sh):

```bash
brew install esphome
```

Check that it works; the version must be 2026.12 or newer:

```bash
esphome version
```

On Linux and Windows follow the
[official instructions](https://esphome.io/guides/installing_esphome/). If you already run the
ESPHome Device Builder add-on in Home Assistant, you can use it instead and skip this step.

## 2. Find the Bluetooth addresses

Every wheel, charger and headset is identified by its Bluetooth address. Follow
[How to find a device's Bluetooth address](find-mac-address.md) and write the addresses down.

## 3. Create the configuration

Make a folder for the project and put two files in it.

`secrets.yaml` holds what should not be shared: Wi-Fi credentials, keys and addresses.

```yaml
wifi_ssid: "My Wi-Fi"
wifi_password: "my password"
api_encryption_key: "paste your own key here"
lynx_mac: "AA:BB:CC:DD:EE:01"
charger_mac: "AA:BB:CC:DD:EE:02"
```

`api_encryption_key` protects the link with Home Assistant and the updates over the network, so that
nobody else on it can control your devices or reflash the board. Generate your own with
`openssl rand -base64 32`, or copy the random key shown on the
[ESPHome API page](https://esphome.io/components/api/). The names must match the ones after
`!secret` in your configuration: `one-wheel.yaml` expects `wheel_mac`, `wheels-and-charger.yaml`
one address per device.

`euc.yaml` is the configuration itself. Start from one of the
[examples](../../examples/): `one-wheel.yaml` or `wheels-and-charger.yaml`. Set `variant` to the chip
of your board and keep only the devices you own. Each device is one list item:

| Device | Package | Extra `vars` |
|---|---|---|
| Leaperkim (Veteran) or Nosfet wheel | `packages/leaperkim.yaml` | — |
| Inmotion V11 | `packages/inmotion-v11.yaml` | — |
| HW Smart Charger | `packages/hw-smart-charger.yaml` | `max_voltage`, `max_current`; `password` if one is set |
| Fodsports FX7 headset | `packages/fodsports-fx7-shared.yaml` once, then `packages/fodsports-fx7.yaml` per headset | — |

Every item needs `id`, `name` and `mac`. Choose the `id` once and do not change it later: Home
Assistant ties entity names and history to it.

For the charger, `max_voltage` is the full voltage of the largest battery you charge (cells in
series × 4.2 V: 126 for 30S, 151.2 for 36S) and `max_current` is the highest current, in amperes,
that your battery, its charge port and the wall socket can take. The charger never gets a setting
above these.

With more than three devices add the number of Bluetooth connections; all headsets together count
as one:

```yaml
esp32_ble:
  max_connections: 4
```

### Optional: entities that are off by default

Commands that have not yet been checked on real hardware are left out until you ask for them by
listing the entity. `!extend` addresses the component of a device by its id plus `_euc` or
`_charger`:

```yaml
euc_inmotion:
  - id: !extend v11_euc
    headlight: {}
    beep: {}
```

On Leaperkim and Nosfet wheels the `chant` button is such an entity: it beeps the football chant
rhythm (two, three, four, two) in short quiet beeps.

### Optional: set the wheel's clock

A Leaperkim or Nosfet wheel stamps its event log with its own clock. Give the wheel a time source
and the board sets that clock once after each connection:

```yaml
time:
  - platform: homeassistant
    id: ha_time

euc_leaperkim:
  - id: !extend lynx_euc
    time_id: ha_time
```

### Optional: the board's own web page

With the `web_server` component the board serves a page that shows and operates every entity. To
split that page by device, declare one group per device and pass its id as `web_group`:

```yaml
web_server:
  version: 3
  sorting_groups:
    - id: lynx_group
      name: "Veteran Lynx"

packages:
  euc:
    url: https://github.com/vaninanton/esphome-euc
    files:
      - path: packages/leaperkim.yaml
        vars: {id: lynx, name: "Veteran Lynx", mac: !secret lynx_mac, web_group: lynx_group}

switch:
  - id: !extend lynx_connect   # the Connect switch of the device with id "lynx"
    web_server:
      sorting_group_id: lynx_group
```

Anyone who can open that page can switch the charger on, so set `web_server: auth:` unless the
network is yours alone.

## 4. Flash the board

Connect the board by USB and run, inside the project folder:

```bash
esphome run euc.yaml
```

The first build downloads the toolchain and takes 10–20 minutes; later builds take a minute or two.
When asked, choose the USB serial port. After flashing, the log appears in the terminal: within a
minute you should see the board join Wi-Fi and connect to your devices.

Later updates do not need the cable: run the same command and choose the network (OTA) option.

## 5. Add it to Home Assistant

Home Assistant finds the board by itself: open **Settings → Devices & services** and confirm the
discovered ESPHome device; if it asks for the encryption key, paste `api_encryption_key`. Each
wheel, charger and headset appears as its own device.

## If something goes wrong

| Symptom | What to do |
|---|---|
| The build stops with "… Bluetooth devices are configured, but only … connections are enabled" | Add the `esp32_ble:` block it prints |
| A device stays "Connected: off" | Its phone app is probably connected to it: close the app. Check the address, and that the device is switched on and within a few metres |
| The phone app cannot find the device any more | The ESP32 holds the only connection. Turn the device's `Connect` switch off in Home Assistant, use the app, then turn it back on |
| The charger's `Connect` switch turns itself off | The charger rejected the password. Correct `password` in the configuration and flash again |
| A headset shows no battery level | It reports only for a short time after switching on, and at most once in five minutes. Switch it off and on |
| No serial port is offered | The cable is charge-only, or the board needs its BOOT button held while plugging in |
