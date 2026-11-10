#include "stubs/Arduino.h"
template <typename T> inline const T& max(const T& a, const T& b) { return a > b ? a : b; }
template <typename T> inline const T& min(const T& a, const T& b) { return a < b ? a : b; }
#include "../STM32_Mecanum_GATEWAY_V3/STM32_Mecanum_GATEWAY_V3.ino"
#include <cassert>
#include <cstdio>
int main() {
  stubNowMs = 100;
  // open-loop diagonal-left: FL+RR active, FR/RL idle -> brake idle wheels
  processCommand("MODE,MANUAL"); processCommand("SAFETY,0");
  processCommand("WHEELRPM,MANUAL,20.0,0.0,0.0,20.0"); processCommand("HB");
  stubNowMs = 130; motorControl();
  assert(motorPWM[0] == MIN_DRIVE_PWM && motorPWM[3] == MIN_DRIVE_PWM);
  assert(motorPWM[1] == 0 && motorPWM[2] == 0);
  assert(stubPwm[FR_PWM] == 255 && stubDigital[FR_IN1] == LOW && stubDigital[FR_IN2] == LOW);
  assert(stubPwm[RL_PWM] == 255 && stubDigital[RL_IN1] == LOW && stubDigital[RL_IN2] == LOW);
  assert(stubPwm[FL_PWM] == MIN_DRIVE_PWM && stubDigital[FL_IN1] != stubDigital[FL_IN2]);
  // closed loop: small PID output on idle wheels, not +-100 slam
  processCommand("PID,2.0,0.5,0.0"); processCommand("PIDEN,1");
  processCommand("WHEELRPM,MANUAL,20.0,0.0,0.0,20.0");
  stubNowMs = 150; processCommand("RPM4,20.0,-3.0,3.0,20.0"); processCommand("HB");
  stubNowMs = 180; motorControl();
  assert(motorPWM[1] > 0 && motorPWM[1] < MIN_DRIVE_PWM);
  assert(motorPWM[2] < 0 && motorPWM[2] > -MIN_DRIVE_PWM);
  // STOP -> coast, robot pushable
  processCommand("STOP"); stubNowMs = 200; motorControl();
  assert(stubPwm[FL_PWM]==0 && stubPwm[FR_PWM]==0 && stubPwm[RL_PWM]==0 && stubPwm[RR_PWM]==0);
  std::puts("firmware idle-wheel fix checks: OK");
  return 0;
}
