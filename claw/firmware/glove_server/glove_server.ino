// ---------------------------------------------------------------------------
// Glove server: BLE server that sends a pose number (0-4) to the claw client.
//
// Type a number 0-4 into the Serial Monitor (send with Enter) and it is sent
// to the connected client as a single byte via a BLE notification.
// ---------------------------------------------------------------------------
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// Must match the client.
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

const int MAX_POSE = 4;   // valid poses are 0..MAX_POSE

BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;

bool deviceConnected = false;
bool needAdvertising = false;
uint8_t currentPose = 0;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) {
    deviceConnected = true;
    Serial.println("Client connected.");
  }
  void onDisconnect(BLEServer* s) {
    deviceConnected = false;
    needAdvertising = true;   // restart advertising from loop()
    Serial.println("Client disconnected.");
  }
};

void setup() {
  Serial.begin(115200);
  delay(1500);  // give USB serial time to come up on the Nano ESP32
  Serial.println("Glove server starting...");

  BLEDevice::init("HAND-Glove");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService* pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
      CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pCharacteristic->addDescriptor(new BLE2902());   // needed for notifications
  pCharacteristic->setValue(&currentPose, 1);
  pService->start();

  // The client finds us by the service UUID in the advertisement.
  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("Advertising. Type a pose number (0-4) and press Enter.");
}

void loop() {
  // Restart advertising after a disconnect.
  if (needAdvertising) {
    delay(500);
    BLEDevice::startAdvertising();
    Serial.println("Advertising again.");
    needAdvertising = false;
  }

  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.length() == 0) return;

    // Strict check: exactly one digit, 0..MAX_POSE.
    // (toInt() would silently turn text like "abc" into 0, i.e. the rest pose.)
    if (input.length() != 1 || input[0] < '0' || input[0] > '0' + MAX_POSE) {
      Serial.printf("Invalid input \"%s\". Enter a number from 0 to %d.\n",
                    input.c_str(), MAX_POSE);
      return;
    }

    currentPose = input[0] - '0';
    pCharacteristic->setValue(&currentPose, 1);  // so a reading client sees the latest value

    if (deviceConnected) {
      pCharacteristic->notify();
      Serial.printf("Sent pose %d\n", currentPose);
    } else {
      Serial.printf("Pose %d stored, but no client is connected.\n", currentPose);
    }
  }

  delay(20);
}
