#include <assert.h>
#include <math.h>

#include "../ESP32_IO_BRIDGE_V4/encoder_filter.h"
#include "../STM32_Mecanum_GATEWAY_V3/cross_coupling.h"

int main() {
  const float alpha = encoderLpfAlpha(0.05f, 3.0f);
  assert(alpha > 0.60f && alpha < 0.62f);
  assert(encoderLpfAlpha(0.0f, 3.0f) == 0.0f);

  const float target[4] = {40.0f, -40.0f, -40.0f, 40.0f};
  const float measured[4] = {30.0f, -40.0f, -40.0f, 40.0f};
  float correction[4] = {0, 0, 0, 0};
  crossCouplingRpmCorrection(target, measured, 0.20f, correction);
  assert(fabsf(correction[0] - 1.5f) < 1e-5f); // lagging FL gets more drive
  assert(fabsf(correction[1] - 0.5f) < 1e-5f);
  assert(fabsf(correction[2] - 0.5f) < 1e-5f);
  assert(fabsf(correction[3] + 0.5f) < 1e-5f);

  const float uniformMeasured[4] = {32.0f, -32.0f, -32.0f, 32.0f};
  crossCouplingRpmCorrection(target, uniformMeasured, 0.20f, correction);
  for (int i = 0; i < 4; ++i) assert(fabsf(correction[i]) < 1e-5f);

  const float diagonalTarget[4] = {40.0f, 0.0f, 0.0f, 40.0f};
  crossCouplingRpmCorrection(diagonalTarget, measured, 0.20f, correction);
  assert(correction[1] == 0.0f && correction[2] == 0.0f);
  return 0;
}
