#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// These UUIDs must match ClawBLELoadFeedback.ino.
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define LOAD_CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a9"

const int MAX_POSE = 4;

BLEServer *pServer = nullptr;
BLECharacteristic *pCharacteristic = nullptr;

volatile bool deviceConnected = false;
volatile bool needAdvertising = false;
uint8_t currentPose = 0;

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) {
    deviceConnected = true;
    Serial.println("Client connected.");
  }
  void onDisconnect(BLEServer *) {
    deviceConnected = false;
    needAdvertising = true;
    Serial.println("Client disconnected.");
  }
};

class LoadCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) {
    const auto value = characteristic->getValue();
    if (value.length() != 6) {
      Serial.printf("Ignoring load packet of %u bytes; expected 6.\n",
                    static_cast<unsigned>(value.length()));
      return;
    }
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(value.c_str());
    uint16_t magnitude[3];
    for (int i = 0; i < 3; ++i) {
      magnitude[i] = static_cast<uint16_t>(bytes[2 * i]) |
                     (static_cast<uint16_t>(bytes[2 * i + 1]) << 8);
      if (magnitude[i] > 1000) {
        Serial.println("Ignoring load packet with a value above 1000.");
        return;
      }
    }
    Serial.printf("Load intensity: ID1=%u ID2=%u ID3=%u (each 0-1000)\n",
                  magnitude[0], magnitude[1], magnitude[2]);
  }
};

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("Glove server starting...");

  BLEDevice::init("HAND-Glove");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
      CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pCharacteristic->addDescriptor(new BLE2902());
  pCharacteristic->setValue(&currentPose, 1);

  BLECharacteristic *pLoadCharacteristic = pService->createCharacteristic(
      LOAD_CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pLoadCharacteristic->setCallbacks(new LoadCallbacks());
  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("Advertising. Type a pose number (0-4) and press Enter.");
  Serial.println("Claw load intensities will appear here as ID1, ID2, ID3.");
}

void loop() {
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

    if (input.length() != 1 || input[0] < '0' || input[0] > '0' + MAX_POSE) {
      Serial.printf("Invalid input \"%s\". Enter a number from 0 to %d.\n",
                    input.c_str(), MAX_POSE);
      return;
    }

    currentPose = input[0] - '0';
    pCharacteristic->setValue(&currentPose, 1);
    if (deviceConnected) {
      pCharacteristic->notify();
      Serial.printf("Sent pose %d\n", currentPose);
    } else {
      Serial.printf("Pose %d stored, but no client is connected.\n", currentPose);
    }
  }
  delay(20);
}
