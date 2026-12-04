// GLOVE CODE



#include <ArduinoBLE.h>

// 1. Define a custom Service using a 128-bit UUID
BLEService ledService("19B10000-E8F2-537E-4F6C-D104768A1214");

// 2. Define a Characteristic inside that service (1 byte, readable and writable)
BLEByteCharacteristic switchCharacteristic("19B10001-E8F2-537E-4F6C-D104768A1214", BLERead | BLEWrite);

void setup() {
  Serial.begin(9600);
  pinMode(LED_BUILTIN, OUTPUT);

  // Initialize BLE hardware
  if (!BLE.begin()) {
    Serial.println("Starting BLE failed!");
    while (1);
  }

  // 3. Set device name and attach the characteristic to the service
  BLE.setLocalName("ArduinoLED");
  BLE.setAdvertisedService(ledService);
  ledService.addCharacteristic(switchCharacteristic);
  BLE.addService(ledService);

  // Set an initial value and start broadcasting
  switchCharacteristic.writeValue(0);
  BLE.advertise();
}

void loop() {
  // Listen for a central device (e.g., phone) to connect
  BLEDevice central = BLE.central();

  if (central) {
    while (central.connected()) {
      // Check if the phone wrote a new value to the characteristic
      if (switchCharacteristic.written()) {
        if (switchCharacteristic.value() > 0) {
          digitalWrite(LED_BUILTIN, HIGH); // Turn LED on
        } else {
          digitalWrite(LED_BUILTIN, LOW);  // Turn LED off
        }
      }
    }
  }
}


// CLAW CODE

#include <ArduinoBLE.h>

const char* serviceUUID = "19B10000-E8F2-537E-4F6C-D104768A1214";
const char* charUUID    = "19B10001-E8F2-537E-4F6C-D104768A1214";

void setup() {
  Serial.begin(9600);
  BLE.begin();
  // Scan specifically for the Peripheral's service UUID
  BLE.scanForUuid(serviceUUID);
}

void loop() {
  BLEDevice peripheral = BLE.available();

  if (peripheral) {
    BLE.stopScan();
    if (peripheral.connect()) {
      peripheral.discoverAttributes();
      BLECharacteristic numberChar = peripheral.characteristic(charUUID);

      // Subscribe to automatic updates
      if (numberChar && numberChar.canSubscribe()) {
        numberChar.subscribe();
      }

      while (peripheral.connected()) {
        if (numberChar.valueUpdated()) {
          int receivedNumber = 0;
          numberChar.readValue(receivedNumber);
          Serial.print("Received: ");
          Serial.println(receivedNumber);
        }
      }
    }
    // Resume scanning if disconnected
    BLE.scanForUuid(serviceUUID);
  }
}