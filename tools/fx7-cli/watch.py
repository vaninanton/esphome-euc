import asyncio, sys, time
from bleak import BleakScanner

GAIA = '00001100-d102-11e1-9b23-00025b00a5a5'
FP   = '0000fe2c-0000-1000-8000-00805f9b34fb'
seen = {}
start = time.time()

def hit(dev, adv):
    name = (adv.local_name or dev.name or '')
    uuids = [u.lower() for u in (adv.service_uuids or [])]
    sdata = {k.lower(): v for k, v in (adv.service_data or {}).items()}
    if 'FODSPORT' in name.upper() or 'FX7' in name.upper() \
       or GAIA in uuids or FP in uuids or FP in sdata:
        key = dev.address
        line = '%6.1fs %4d dBm %-38s %-20s' % (time.time()-start, adv.rssi, dev.address, name or '(без имени)')
        if uuids: line += ' сервисы: ' + ','.join(uuids)
        if sdata: line += ' данные: ' + ';'.join('%s=%s' % (k[4:8], v.hex()) for k, v in sdata.items())
        if seen.get(key) != line[8:]:
            seen[key] = line[8:]
            print(line, flush=True)

async def main():
    scanner = BleakScanner(detection_callback=hit)
    await scanner.start()
    await asyncio.sleep(float(sys.argv[1]) if len(sys.argv) > 1 else 25)
    await scanner.stop()
    print('--- конец наблюдения, подходящих устройств: %d ---' % len(seen))

asyncio.run(main())
