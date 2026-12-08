// ---------------------------------------------------------------------------
// Glove server: real-time EMG grip classification + BLE pose output.
//
// Samples the two ENV channels, classifies G00/G01/G02/G04/G09 with the
// on-board model, and sends the stable result to the connected claw client as
// a single pose byte (0-4) via a BLE notification whenever it changes.
//
// Open THIS folder in Arduino IDE; keep config.h, inference.h, model_data.h
// beside the .ino.
// ---------------------------------------------------------------------------
#include <Arduino.h>
#include <stdarg.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "config.h"
#include "inference.h"

#if !defined(ARDUINO_ARCH_ESP32)
#error "Select an ESP32 board, e.g. DOIT ESP32 DEVKIT V1."
#endif

// Must match the client.
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

const int MAX_POSE = 4;   // valid poses are 0..MAX_POSE
static_assert(grip_model::kClasses == MAX_POSE + 1,
              "Each model class must map to exactly one pose.");

// Pose number = the grip's position in grip_model::kGripIds {0, 1, 2, 4, 9}:
//   G00 (Rest) -> 0, G01 -> 1, G02 -> 2, G04 -> 3, G09 -> 4
int gripToPose(int gripId) {
  for (int k = 0; k < grip_model::kClasses; ++k) {
    if (grip_model::kGripIds[k] == gripId) return k;
  }
  return -1;
}

// ---- BLE state -------------------------------------------------------------
BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;

// Written from the BLE task, read from loop().
volatile bool deviceConnected = false;
volatile bool connectEvent = false;
volatile bool disconnectEvent = false;

bool needAdvertising = false;
uint32_t disconnectedAtMs = 0;
const uint32_t kReadvertiseDelayMs = 500;

uint8_t currentPose = 0;   // value the characteristic holds (starts at Rest)
int lastSentPose = -1;     // -1 until the first stable grip is published

// Callbacks only set flags; all Serial output happens in loop() so the BLE
// task never blocks on the serial port.
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) {
    deviceConnected = true;
    connectEvent = true;
  }
  void onDisconnect(BLEServer* s) {
    deviceConnected = false;
    disconnectEvent = true;
  }
};

// ---- Classifier state ------------------------------------------------------
grip::StreamClassifier classifier(grip_config::kConsecutivePredictions,
                                  grip_config::kHopSamples);
uint32_t nextSampleUs = 0;

// Never wait for USB/Serial while acquiring. Skip a line if the TX buffer
// cannot accept it immediately; classification continues normally.
void logLine(const char* fmt, ...) {
  char line[64];
  va_list args;
  va_start(args, fmt);
  const int n = vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  if (n > 0 && n < static_cast<int>(sizeof(line)) &&
      Serial.availableForWrite() >= n) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), n);
  }
}

void publishPose(int pose) {
  currentPose = static_cast<uint8_t>(pose);
  pCharacteristic->setValue(&currentPose, 1);  // so a reading client sees the latest value
  if (deviceConnected) {
    pCharacteristic->notify();
    logLine("Sent pose %d\n", pose);
  } else {
    logLine("Pose %d stored, but no client is connected.\n", pose);
  }
  lastSentPose = pose;
}

void handlePrediction(const grip::Prediction& prediction) {
  if (prediction.stableGrip < 0) {
    logLine("Waiting for a stable grip...\n");
    return;  // keep the last published pose
  }
  logLine("Grip %d\n", prediction.stableGrip);

  const int pose = gripToPose(prediction.stableGrip);
  if (pose >= 0 && pose <= MAX_POSE && pose != lastSentPose) {
    publishPose(pose);
  }
}

void handleBleEvents() {
  if (connectEvent) {
    connectEvent = false;
    logLine("Client connected.\n");
  }
  if (disconnectEvent) {
    disconnectEvent = false;
    needAdvertising = true;
    disconnectedAtMs = millis();
    logLine("Client disconnected.\n");
  }
  // Restart advertising after a disconnect without blocking sampling.
  if (needAdvertising && millis() - disconnectedAtMs >= kReadvertiseDelayMs) {
    BLEDevice::startAdvertising();
    needAdvertising = false;
    logLine("Advertising again.\n");
  }
}

void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(grip_config::kSerialBaud);
  delay(1500);  // give USB serial time to come up
  Serial.println("Glove server starting...");

  // ADC setup. Units/channel order must match training (see config.h).
  analogReadResolution(grip_config::kAdcBits);
  analogSetPinAttenuation(grip_config::kForearmPin, ADC_11db);
  analogSetPinAttenuation(grip_config::kWristPin, ADC_11db);
  pinMode(grip_config::kForearmPin, INPUT);
  pinMode(grip_config::kWristPin, INPUT);

  // BLE server.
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

  Serial.println("Advertising. Waiting for a stable grip...");
  // Startup serial/BLE work is complete before the first acquisition deadline.
  nextSampleUs = micros() + grip_config::kSamplePeriodUs;
}

void loop() {
  handleBleEvents();

  const uint32_t now = micros();
  const int32_t lateness = static_cast<int32_t>(now - nextSampleUs);
  if (lateness < 0) return;

  if (static_cast<uint32_t>(lateness) > grip_config::kSamplePeriodUs / 2) {
    classifier.reset();
    // Discard incomplete/stale data. Never manufacture samples or catch up
    // with a burst of back-to-back ADC reads after a timing stall.
    nextSampleUs = now + grip_config::kSamplePeriodUs;
  } else {
    nextSampleUs += grip_config::kSamplePeriodUs;
  }

  const float forearm = analogRead(grip_config::kForearmPin)
      * (grip_config::kAdcReferenceVolts / grip_config::kAdcMaxCount);
  const float wrist = analogRead(grip_config::kWristPin)
      * (grip_config::kAdcReferenceVolts / grip_config::kAdcMaxCount);

  // ADC reads are sequential. Their units/channel order must match training.
  grip::Prediction prediction;
  if (classifier.push(forearm, wrist, prediction)) {
    handlePrediction(prediction);
  }
}
