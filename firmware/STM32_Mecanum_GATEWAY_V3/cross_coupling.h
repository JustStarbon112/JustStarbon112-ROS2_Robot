#pragma once

#include <math.h>

// CCC on normalized tracking error, only across wheels with a nonzero target.
// It preserves the Mecanum wheel-speed ratios/signs and corrects relative
// tracking error; ordinary PID remains responsible for common-mode error.
inline void crossCouplingRpmCorrection(
    const float targetRpm[4], const float measuredRpm[4], float gain,
    float correctionRpm[4]) {
  float normalizedError[4] = {0, 0, 0, 0};
  float errorSum = 0.0f;
  int active = 0;
  gain = fminf(1.0f, fmaxf(0.0f, gain));

  for (int i = 0; i < 4; ++i) {
    const float target = targetRpm[i];
    const float magnitude = fabsf(target);
    if (magnitude < 5.0f) continue;
    const float direction = target >= 0.0f ? 1.0f : -1.0f;
    float error = (magnitude - measuredRpm[i] * direction) / magnitude;
    error = fminf(1.0f, fmaxf(-1.0f, error));
    normalizedError[i] = error;
    errorSum += error;
    ++active;
  }

  const float meanError = active ? errorSum / active : 0.0f;
  for (int i = 0; i < 4; ++i) {
    const float target = targetRpm[i];
    const float magnitude = fabsf(target);
    if (magnitude < 5.0f || active < 2) {
      correctionRpm[i] = 0.0f;
      continue;
    }
    const float direction = target >= 0.0f ? 1.0f : -1.0f;
    const float limit = 0.25f * magnitude;
    const float correction = gain * (normalizedError[i] - meanError) * magnitude * direction;
    correctionRpm[i] = fminf(limit, fmaxf(-limit, correction));
  }
}
