#pragma once

// Portable inference: inputs must already match the recorded ENV sample units.
// No analog conversion, baseline subtraction, or smoothing is done here.
#include <math.h>
#include "model_data.h"

namespace grip {

static_assert(grip_model::kChannels == 2, "Two ENV channels are required.");
static_assert(grip_model::kClasses == 5, "Expected five gesture classes.");
static_assert(grip_model::kWindowSamples > 0, "Window size must be positive.");

struct Prediction {
  bool valid;
  int rawGrip;     // Original gesture ID, not a dense model index.
  int stableGrip;  // -1 until the streaming consecutive-vote requirement is met.
  float score;    // Raw winning class posterior; not a calibrated confidence.
  float rms[grip_model::kChannels];
  float feature[grip_model::kChannels];  // log(1 + RMS), before standardization.
  float logits[grip_model::kClasses];
  float probabilities[grip_model::kClasses];

  Prediction() : valid(false), rawGrip(-1), stableGrip(-1), score(0.0f) {
    for (int c = 0; c < grip_model::kChannels; ++c) {
      rms[c] = feature[c] = 0.0f;
    }
    for (int k = 0; k < grip_model::kClasses; ++k) {
      logits[k] = probabilities[k] = 0.0f;
    }
  }
};

inline bool validSample(float value) {
  return isfinite(value) && value >= 0.0f;
}

inline Prediction classifyRms(const float rms[grip_model::kChannels]) {
  Prediction result;
  float standardized[grip_model::kChannels];
  for (int c = 0; c < grip_model::kChannels; ++c) {
    if (!validSample(rms[c]) || !isfinite(grip_model::kScale[c]) ||
        grip_model::kScale[c] <= 0.0f) return Prediction();
    result.rms[c] = rms[c];
    result.feature[c] = log1pf(rms[c]);
    standardized[c] = (result.feature[c] - grip_model::kMean[c]) /
                      grip_model::kScale[c];
    if (!isfinite(standardized[c])) return Prediction();
  }
  int best = 0;
  for (int k = 0; k < grip_model::kClasses; ++k) {
    float value = grip_model::kIntercept[k];
    for (int c = 0; c < grip_model::kChannels; ++c) {
      value += standardized[c] * grip_model::kCoef[k][c];
    }
    if (!isfinite(value)) return Prediction();
    result.logits[k] = value;
    if (value > result.logits[best]) best = k;
  }
  float total = 0.0f;
  for (int k = 0; k < grip_model::kClasses; ++k) {
    result.probabilities[k] = expf(result.logits[k] - result.logits[best]);
    total += result.probabilities[k];
  }
  if (!isfinite(total) || total <= 0.0f) return Prediction();
  for (int k = 0; k < grip_model::kClasses; ++k) {
    result.probabilities[k] /= total;
  }
  result.valid = true;
  result.rawGrip = grip_model::kGripIds[best];
  result.stableGrip = result.rawGrip;
  result.score = result.probabilities[best];
  return result;
}

inline Prediction classifyWindow(
    const float samples[grip_model::kWindowSamples][grip_model::kChannels]) {
  double sums[grip_model::kChannels] = {0.0, 0.0};
  for (int t = 0; t < grip_model::kWindowSamples; ++t) {
    for (int c = 0; c < grip_model::kChannels; ++c) {
      if (!validSample(samples[t][c])) return Prediction();
      const double value = samples[t][c];
      sums[c] += value * value;
    }
  }
  float rms[grip_model::kChannels];
  for (int c = 0; c < grip_model::kChannels; ++c) {
    rms[c] = static_cast<float>(sqrt(sums[c] / grip_model::kWindowSamples));
  }
  return classifyRms(rms);
}

class ConsecutiveVote {
 public:
  explicit ConsecutiveVote(int required = 3)
      : required_(required > 0 ? required : 1) { reset(); }

  void reset() { candidate_ = stable_ = -1; count_ = 0; }

  int update(int rawGrip) {
    if (rawGrip < 0) { reset(); return -1; }
    if (rawGrip == candidate_) {
      if (count_ < required_) ++count_;
    } else {
      candidate_ = rawGrip;
      count_ = 1;
    }
    if (count_ >= required_) stable_ = candidate_;
    return stable_;
  }

 private:
  int required_, candidate_, stable_, count_;
};

class StreamClassifier {
 public:
  explicit StreamClassifier(int consecutivePredictions = 3, int hopSamples = 25)
      : hop_(hopSamples > 0 ? hopSamples : 1), vote_(consecutivePredictions) {
    reset();
  }

  void reset() {
    write_ = filled_ = sincePrediction_ = 0;
    vote_.reset();
  }

  // Returns true only when an output event is ready. An invalid sample emits an
  // invalid prediction immediately and clears both window and stable gesture.
  bool push(float channel1, float channel2, Prediction& result) {
    result = Prediction();
    if (!validSample(channel1) || !validSample(channel2)) {
      reset();
      return true;
    }
    samples_[write_][0] = channel1;
    samples_[write_][1] = channel2;
    write_ = (write_ + 1) % grip_model::kWindowSamples;
    if (filled_ < grip_model::kWindowSamples) {
      ++filled_;
      if (filled_ < grip_model::kWindowSamples) return false;
    } else {
      ++sincePrediction_;
      if (sincePrediction_ < hop_) return false;
    }
    sincePrediction_ = 0;
    // RMS is insensitive to ring order; no copy or reordered window is needed.
    result = classifyWindow(samples_);
    if (!result.valid) {
      reset();
      return true;
    }
    result.stableGrip = vote_.update(result.rawGrip);
    return true;
  }

 private:
  float samples_[grip_model::kWindowSamples][grip_model::kChannels];
  int hop_, write_, filled_, sincePrediction_;
  ConsecutiveVote vote_;
};

}  // namespace grip
