import asyncio
from bleak import BleakScanner

async def main():
    found = await BleakScanner.discover(timeout=12.0, return_adv=True)
    rows = []
    for addr, (dev, adv) in found.items():
        name = adv.local_name or dev.name or ''
        rows.append((adv.rssi if adv.rssi is not None else -999, addr, name, adv))
    rows.sort(reverse=True)
    print('найдено устройств: %d\n' % len(rows))
    for rssi, addr, name, adv in rows:
        mark = '  <<<' if name and ('FODSPORT' in name.upper() or 'FX7' in name.upper()) else ''
        print('%4d dBm  %-38s %s%s' % (rssi, addr, name or '(без имени)', mark))
        if adv.service_uuids:
            print('              сервисы: %s' % ', '.join(adv.service_uuids))
        if adv.manufacturer_data:
            for cid, data in adv.manufacturer_data.items():
                print('              производитель 0x%04x: %s' % (cid, data.hex(' ')))
        if adv.service_data:
            for u, data in adv.service_data.items():
                print('              данные сервиса %s: %s' % (u, data.hex(' ')))

asyncio.run(main())
