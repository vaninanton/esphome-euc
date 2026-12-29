# ESPHome EUC

[Русская версия](README.ru.md)

Connect electric unicycles, their charger and intercom headsets to Home Assistant with one ESP32.

The ESP32 talks to each device over Bluetooth and shows it in Home Assistant as a separate device
with its own sensors and controls. You list only the devices you own: one wheel and a charger, or
a garage full of them.

## What you can do with it

- See battery level, voltage, cell balance, temperatures and mileage of a parked wheel.
- Know when a wheel is charging and when it is done.
- Set the charge limit of the wheel and the voltage and current of the charger, and start or stop
  charging from an automation.
- Switch the headlight, reset the trip meter, find a wheel by its beep.
- See the battery level of intercom headsets before a ride.

## Supported devices

| Device | Protocol reference | Status |
|---|---|---|
| Leaperkim Veteran Lynx | [leaperkim.md](docs/protocols/leaperkim.md) | in development, tested hardware |
| Nosfet Aero, Nosfet Xeno | [leaperkim.md](docs/protocols/leaperkim.md) | in development, tested hardware |
| Other Leaperkim and Nosfet wheels | [leaperkim.md](docs/protocols/leaperkim.md) | expected to work, testers wanted |
| Inmotion V11 | [inmotion-v2.md](docs/protocols/inmotion-v2.md) | in development |
| HW Smart Charger (GULI) | [hw-smart-charger.md](docs/protocols/hw-smart-charger.md) | in development, tested hardware |
| Fodsports FX7 headset | [fodsports-fx7.md](docs/protocols/fodsports-fx7.md) | in development, battery level and presence only |

KingSong and Begode wheels are not supported yet. If you own one and are willing to test, open an
issue.

## What you need

- An ESP32 board. ESP32, ESP32-C3, ESP32-C6 and ESP32-S3 are suitable.
- [ESPHome](https://esphome.io) 2026.12 or newer.
- Home Assistant with the ESPHome integration.
- The Bluetooth address of each device: see [How to find a device's Bluetooth address](docs/guides/find-mac-address.md).

## Quick start

The short version; the [installation guide](docs/guides/installation.md) walks through every step,
starting with installing ESPHome.

1. Find the Bluetooth address of every device you want to connect, following the
   [guide](docs/guides/find-mac-address.md).
2. Create `secrets.yaml` next to your configuration with your Wi-Fi credentials, an API encryption
   key and the addresses, as in the
   [installation guide](docs/guides/installation.md#3-create-the-configuration).
3. Create your configuration. One list item per device is all it takes:

   ```yaml
   esphome:
     name: euc

   esp32:
     variant: esp32c6
     framework:
       type: esp-idf

   wifi:
     ssid: !secret wifi_ssid
     password: !secret wifi_password

   api:
     encryption:
       key: !secret api_encryption_key

   ota:
     - platform: esphome
       encryption:   # uses the API key

   packages:
     euc:
       url: https://github.com/vaninanton/esphome-euc
       ref: main
       files:
         - path: packages/leaperkim.yaml
           vars:
             id: lynx
             name: "Veteran Lynx"
             mac: !secret lynx_mac
         - path: packages/hw-smart-charger.yaml
           vars:
             id: charger
             name: "Fast charger"
             mac: !secret charger_mac
             max_voltage: 151.2   # full voltage of your largest battery
             max_current: 10      # amperes
   ```

4. Flash the board:

   ```bash
   esphome run euc.yaml
   ```

Home Assistant discovers the ESP32 and shows each wheel, charger and headset as its own device.

More complete configurations are in [`examples/`](examples/).

## Good to know

- **One connection per device.** A wheel or charger accepts a single Bluetooth connection. While
  the ESP32 holds it, the manufacturer's phone app cannot connect. Every wheel and charger has a
  `Connect` switch in Home Assistant that releases it.
- **An ESP32 holds only a few Bluetooth connections at once.** Five is the practical limit and six
  is the hard limit of the ESP32 Bluetooth stack. All Fodsports headsets together count as one.
  The configuration is rejected at build time if it lists more. For more devices, add a second
  ESP32. Three connections are enabled by default; for more, add `esp32_ble:` with
  `max_connections: <number of devices>` to your configuration. The build tells you if it is
  missing.
- **Range is a few metres.** Put the ESP32 where the wheels are parked.

## Safety

This project controls chargers and vehicles with large lithium batteries.

- Commands that change how a wheel rides (speed limits, pedal settings, calibration) are not
  exposed.
- Commands that can damage a device (firmware update mode, charger calibration and hard limits)
  are not implemented at all.
- Never leave charging unattended on the strength of an automation alone. Bluetooth links drop,
  and an automation that did not run cannot stop a charger.

## Documentation

- [Installation, step by step](docs/guides/installation.md)
- [How to find a device's Bluetooth address](docs/guides/find-mac-address.md)
- Protocol references: [Leaperkim / Nosfet](docs/protocols/leaperkim.md),
  [Inmotion V2](docs/protocols/inmotion-v2.md),
  [HW Smart Charger](docs/protocols/hw-smart-charger.md),
  [Fodsports FX7](docs/protocols/fodsports-fx7.md)

## Contributing

Reports from owners of other models are the most useful contribution: a log of what the firmware
shows next to what the manufacturer's app shows is often enough to add a model. Pull requests are
welcome.

## License

[MIT](LICENSE)
