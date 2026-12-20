import asyncio, sys
from bleak import BleakClient, BleakScanner

CMD  = '00001101-d102-11e1-9b23-00025b00a5a5'
RESP = '00001102-d102-11e1-9b23-00025b00a5a5'
got = []

def on_notify(_, data):
    b = bytes(data)
    got.append(b)
    cmd = (b[2] << 8) | b[3]
    print('   <- %s   команда 0x%04x%s payload %s' %
          (b.hex(' '), cmd & 0x7fff, ' (ответ)' if cmd & 0x8000 else '', b[4:].hex(' ') or '-'), flush=True)

async def main():
    addr = sys.argv[1]
    frames = sys.argv[2:] or ['000a0300']
    print('ищу устройство...', flush=True)
    dev = await BleakScanner.find_device_by_address(addr, timeout=20.0)
    if not dev:
        print('не найдено в эфире'); return
    print('найдено:', dev.name, dev.address, flush=True)
    async with BleakClient(dev, timeout=25.0) as cl:
        print('подключено:', cl.is_connected, flush=True)
        for s in cl.services:
            print('  сервис', s.uuid)
            for c in s.characteristics:
                print('     ', c.uuid, c.properties)
        await cl.start_notify(RESP, on_notify)
        print('подписка на 1102 включена', flush=True)
        for f in frames:
            data = bytes.fromhex(f)
            print('   -> %s' % data.hex(' '), flush=True)
            try:
                await cl.write_gatt_char(CMD, data, response=True)
            except Exception as e:
                print('   !! запись не удалась: %s: %s' % (type(e).__name__, e), flush=True)
            await asyncio.sleep(1.5)
        await asyncio.sleep(1.5)
        await cl.stop_notify(RESP)
    print('итого получено пакетов:', len(got))

asyncio.run(main())
