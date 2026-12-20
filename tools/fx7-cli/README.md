# fx7-cli — работа с гарнитурой из терминала

Браузерный стенд (`../fx7-probe/`) требует кликов человека: Web Bluetooth не даёт выбрать
устройство без жеста. Эти скрипты обходятся без него — `bleak` работает с CoreBluetooth напрямую.

```bash
python3 -m venv venv && ./venv/bin/pip install bleak

./venv/bin/python scan.py                  # весь эфир BLE
./venv/bin/python watch.py 30              # следить за FX7 и Fast Pair, 30 секунд
./venv/bin/python gaia.py <адрес> 000a0300 # подключиться и отправить кадры GAIA
```

Адрес на macOS — это локальный UUID устройства, а не MAC; берётся из `scan.py` или `watch.py`.
Кадры задаются как hex без пробелов: `000a0300` это `GET_API_VERSION`.

## Запись требует сопряжения

Без классической пары запись в `1101` отбивается с `Insufficient Encryption` /
`Insufficient Authentication`. Лечится сопряжением по классическому Bluetooth:

```bash
brew install blueutil
blueutil --inquiry 15                 # найти классический адрес гарнитуры
blueutil --pair 10-90-41-02-a5-41     # спарить
```

После этого BLE-запись начинает работать немедленно, без перезагрузки и переподключения.
