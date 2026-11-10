#pragma once

#include <math.h>

// Exact first-order low-pass coefficient for a variable encoder sample period.
inline float encoderLpfAlpha(float dtSeconds, float cutoffHz) {
  if (dtSeconds <= 0.0f || cutoffHz <= 0.0f) return 0.0f;
  return 1.0f - expf(-6.28318530718f * cutoffHz * dtSeconds);
}
