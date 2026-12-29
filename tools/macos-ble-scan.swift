// BLE scanner for macOS: prints each nearby device's name and CoreBluetooth UUID.
// macOS never shows the MAC address to applications, only this UUID, which is local to your Mac.
// docs/guides/find-mac-address.md explains how to turn the UUID into a MAC address.
//
// Run: swift tools/macos-ble-scan.swift
import CoreBluetooth
import Foundation

final class Scanner: NSObject, CBCentralManagerDelegate {
    var central: CBCentralManager!
    var seen = Set<String>()

    override init() {
        super.init()
        central = CBCentralManager(delegate: self, queue: nil)
    }

    func centralManagerDidUpdateState(_ c: CBCentralManager) {
        switch c.state {
        case .poweredOn:
            c.scanForPeripherals(withServices: nil, options: nil)
        case .unauthorized:
            print("Bluetooth access denied: allow it for your terminal in System Settings > Privacy & Security > Bluetooth")
        default:
            print("Bluetooth is not ready (state \(c.state.rawValue))")
        }
    }

    func centralManager(_ c: CBCentralManager, didDiscover p: CBPeripheral,
                        advertisementData: [String: Any], rssi RSSI: NSNumber) {
        let name = p.name ?? (advertisementData[CBAdvertisementDataLocalNameKey] as? String) ?? "-"
        if seen.insert(p.identifier.uuidString).inserted {
            print("\(p.identifier.uuidString)  rssi=\(RSSI)  name=\(name)")
        }
    }
}

let scanner = Scanner()
RunLoop.main.run(until: Date(timeIntervalSinceNow: 25))
print("--- done, \(scanner.seen.count) devices")
