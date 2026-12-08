// ESP32 DevKit V1: real-time ENV classification for G00/G01/G02/G04/G09.
// Open THIS folder in Arduino IDE; keep config.h, inference.h, model_data.h
// beside the .ino. Serial output only; no servo or motor commands are sent.
#include <Arduino.h>
#include "config.h"
#include "inference.h"

#if !defined(ARDUINO_ARCH_ESP32)
#error "Select an ESP32 board, e.g. DOIT ESP32 DEVKIT V1."
#endif

grip::StreamClassifier classifier(grip_config::kConsecutivePredictions,
                                  grip_config::kHopSamples);
uint32_t nextSampleUs = 0;

void emitPrediction(const grip::Prediction& prediction) {
  char line[48];
  const int n = prediction.stableGrip >= 0
      ? snprintf(line, sizeof(line), "Grip %d\n", prediction.stableGrip)
      : snprintf(line, sizeof(line), "Waiting for a stable grip...\n");
  // Never wait for USB/Serial while acquiring. Skip a row if the TX buffer
  // cannot accept it immediately; classification continues normally.
  if (n > 0 && n < static_cast<int>(sizeof(line)) && Serial.availableForWrite() >= n) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), n);
  }
}

void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(grip_config::kSerialBaud);
  analogReadResolution(grip_config::kAdcBits);
  analogSetPinAttenuation(grip_config::kForearmPin, ADC_11db);
  analogSetPinAttenuation(grip_config::kWristPin, ADC_11db);
  pinMode(grip_config::kForearmPin, INPUT);
  pinMode(grip_config::kWristPin, INPUT);
  Serial.println("Waiting for a stable grip...");
  // Startup serial work is complete before the first acquisition deadline.
  nextSampleUs = micros() + grip_config::kSamplePeriodUs;
}

void loop() {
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
    emitPrediction(prediction);
  }
}
