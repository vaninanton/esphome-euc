# ESPHome EUC

[English version](README.md)

Подключает моноколёса, их зарядку и гарнитуры-интеркомы к Home Assistant через один ESP32.

ESP32 общается с каждым устройством по Bluetooth и показывает его в Home Assistant отдельным
устройством со своими датчиками и управлением. В конфигурации вы перечисляете только то, что у
вас есть: одно колесо и зарядку или целый гараж.

## Что это даёт

- Видеть заряд, напряжение, разброс напряжений по банкам, температуры и пробег припаркованного
  колеса.
- Знать, когда колесо заряжается и когда зарядка закончилась.
- Задавать предел заряда колеса, напряжение и ток зарядки, включать и выключать зарядку из
  автоматизаций.
- Включать фару, сбрасывать счётчик поездки, находить колесо по звуковому сигналу.
- Видеть заряд гарнитур перед выездом.

## Поддерживаемые устройства

| Устройство | Описание протокола | Состояние |
|---|---|---|
| Leaperkim Veteran Lynx | [leaperkim.md](docs/protocols/leaperkim.md) | в разработке, проверяется на железе |
| Nosfet Aero, Nosfet Xeno | [leaperkim.md](docs/protocols/leaperkim.md) | в разработке, проверяется на железе |
| Другие колёса Leaperkim и Nosfet | [leaperkim.md](docs/protocols/leaperkim.md) | должны работать, нужны проверяющие |
| Inmotion V11 | [inmotion-v2.md](docs/protocols/inmotion-v2.md) | в разработке |
| HW Smart Charger (GULI) | [hw-smart-charger.md](docs/protocols/hw-smart-charger.md) | в разработке, проверяется на железе |
| Гарнитура Fodsports FX7 | [fodsports-fx7.md](docs/protocols/fodsports-fx7.md) | в разработке, только заряд и присутствие |

Колёса KingSong и Begode пока не поддерживаются. Если у вас такое колесо и вы готовы помочь с
проверкой, создайте issue.

## Что понадобится

- Плата ESP32. Подходят ESP32, ESP32-C3, ESP32-C6 и ESP32-S3.
- [ESPHome](https://esphome.io) версии 2026.12 или новее.
- Home Assistant с интеграцией ESPHome.
- Bluetooth-адрес каждого устройства: см. [Как узнать Bluetooth-адрес устройства](docs/guides/find-mac-address.ru.md).

## Быстрый старт

Короткая версия; в [инструкции по установке](docs/guides/installation.ru.md) разобран каждый шаг,
начиная с установки ESPHome.

1. Узнайте Bluetooth-адрес каждого устройства по
   [инструкции](docs/guides/find-mac-address.ru.md).
2. Создайте рядом с конфигурацией файл `secrets.yaml` с данными Wi-Fi, ключом шифрования API
   и адресами — как в
   [инструкции по установке](docs/guides/installation.ru.md#3-создайте-конфигурацию).
3. Создайте конфигурацию. На каждое устройство нужна одна запись в списке:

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
       encryption:   # ключ берётся из api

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
             max_voltage: 151.2   # полное напряжение самой большой батареи
             max_current: 10      # амперы
   ```

4. Прошейте плату:

   ```bash
   esphome run euc.yaml
   ```

Home Assistant обнаружит ESP32 и покажет каждое колесо, зарядку и гарнитуру отдельным устройством.

Более полные конфигурации лежат в [`examples/`](examples/).

## Полезно знать

- **Одно соединение на устройство.** Колесо или зарядка принимают только одно Bluetooth-соединение.
  Пока его держит ESP32, фирменное приложение на телефоне подключиться не сможет. У каждого
  колеса и зарядки в Home Assistant есть переключатель `Connect`, который освобождает соединение.
- **ESP32 держит одновременно лишь несколько Bluetooth-соединений.** Практический предел — пять,
  жёсткий предел Bluetooth-стека ESP32 — шесть. Все гарнитуры Fodsports вместе считаются за одно.
  Если устройств в конфигурации больше, сборка завершится ошибкой. Для большего числа устройств
  добавьте второй ESP32. По умолчанию включено три соединения; если устройств больше, добавьте в
  конфигурацию `esp32_ble:` с `max_connections: <число устройств>`. Сборка сама подскажет, если
  этого не хватает.
- **Дальность — несколько метров.** Ставьте ESP32 там, где стоят колёса.

## Безопасность

Проект управляет зарядными устройствами и транспортом с большими литиевыми батареями.

- Команды, меняющие поведение колеса в езде (пределы скорости, настройки педалей, калибровка),
  наружу не выведены.
- Команды, способные повредить устройство (режим обновления прошивки, калибровки и жёсткие
  пределы зарядки), не реализованы вовсе.
- Не оставляйте зарядку без присмотра в расчёте только на автоматизацию. Bluetooth-связь рвётся,
  а несработавшая автоматизация зарядку не остановит.

## Документация

- [Установка по шагам](docs/guides/installation.ru.md)
- [Как узнать Bluetooth-адрес устройства](docs/guides/find-mac-address.ru.md)
- Описания протоколов (на английском): [Leaperkim / Nosfet](docs/protocols/leaperkim.md),
  [Inmotion V2](docs/protocols/inmotion-v2.md),
  [HW Smart Charger](docs/protocols/hw-smart-charger.md),
  [Fodsports FX7](docs/protocols/fodsports-fx7.md)

## Участие в проекте

Самый полезный вклад — сообщения от владельцев других моделей: журнала с тем, что показывает
прошивка, рядом с тем, что показывает фирменное приложение, часто достаточно, чтобы добавить
модель. Pull request'ы приветствуются.

## Лицензия

[MIT](LICENSE)
