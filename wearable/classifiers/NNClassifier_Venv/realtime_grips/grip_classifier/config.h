#pragma once
#include <stdint.h>

namespace grip_config {
// ESP32 DevKit V1. Match the order used to record NewPosition.txt.
// GPIO 15 and 2 are ADC2 pins: ADC2 cannot be read while Wi-Fi is running
// (BLE only is fine). Both are also boot strapping pins (see README).
static constexpr int kForearmPin = 15;  // Channel 1: lower forearm.
static constexpr int kWristPin = 2;    // Channel 2: closer to wrist.

// Original collection rate was not saved in the TXT. 500 Hz is inherited
// from the repository's earlier firmware, not verified from this recording.
static constexpr uint32_t kSampleRateHz = 500;
static constexpr uint32_t kSamplePeriodUs = 1000000UL / kSampleRateHz;
static constexpr int kHopSamples = 25;
static constexpr int kConsecutivePredictions = 3;
static constexpr uint32_t kSerialBaud = 115200;

// Every recorded value matches this 12-bit nominal-voltage conversion.
// Do not substitute analogReadMilliVolts(): that uses a different calibration.
static constexpr int kAdcBits = 12;
static constexpr float kAdcMaxCount = 4095.0f;
static constexpr float kAdcReferenceVolts = 3.3f;
// No extra baseline subtraction, normalization or smoothing is added.
static_assert(kSampleRateHz > 0 && 1000000UL % kSampleRateHz == 0,
              "Choose an exact whole-microsecond sample period.");
}  // namespace grip_config
