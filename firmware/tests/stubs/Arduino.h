// Minimal Arduino + STM32 core API stub for host-side checking of the
// STM32 Mecanum gateway firmware.  Records pin writes so tests can assert
// on PWM duty and IN1/IN2 brake/coast states.
#pragma once
#include <cstdint>
#include <cstring>
#include <cmath>
#include <cstdlib>
#include <cctype>
#include <string>
#include <algorithm>

#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 2
#define INPUT_PULLUP 3
#define RISING 2
#define PI 3.14159265358979f

// STM32duino-style pin names used by the firmware.
#define PA0 0
#define PA1 1
#define PA2 2
#define PA3 3
#define PA9 9
#define PA10 10
#define PB0 20
#define PB1 21
#define PB10 30
#define PB11 31
#define PB12 32
#define PB13 33
#define PB14 34
#define PB15 35

// Recorded pin state for host tests.
inline int stubPinMode[64] = {};
inline int stubDigital[64] = {};
inline int stubPwm[64] = {};

inline void pinMode(int p, int m) { stubPinMode[p] = m; }
inline void digitalWrite(int p, int v) { stubDigital[p] = v; }
inline int digitalRead(int) { return 0; }
inline void analogWrite(int p, int v) { stubPwm[p] = v; }
inline void analogWriteFrequency(int, int) {}
inline unsigned long stubNowMs = 0;
inline unsigned long millis() { return stubNowMs; }
inline unsigned long micros() { return stubNowMs * 1000; }
inline void delay(unsigned long) {}
inline void delayMicroseconds(unsigned int) {}
inline void noInterrupts() {}
inline void interrupts() {}

template <typename T>
inline T constrain(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }

class String {
 public:
  String() {}
  String(const char* s) : s_(s) {}
  String(const std::string& s) : s_(s) {}
  unsigned int length() const { return (unsigned int)s_.size(); }
  char charAt(unsigned int i) const { return i < s_.size() ? s_[i] : 0; }
  String substring(unsigned int a, unsigned int b) const { return String(s_.substr(a, b - a)); }
  String substring(unsigned int a) const { return String(s_.substr(a)); }
  void trim() {}
  void toUpperCase() { for (char& c : s_) c = (char)toupper((unsigned char)c); }
  int toInt() const { return atoi(s_.c_str()); }
  float toFloat() const { return (float)atof(s_.c_str()); }
  String& operator+=(char c) { s_ += c; return *this; }
  String& operator+=(const char* s) { s_ += s; return *this; }
  String& operator=(const char* s) { s_ = s; return *this; }
  bool operator==(const char* s) const { return s_ == s; }
  const char* c_str() const { return s_.c_str(); }

 private:
  std::string s_;
};

struct FakeSerial {
  void begin(unsigned long) {}
  int available() { return 0; }
  int read() { return -1; }
  void print(const char*) {}
  void print(const String&) {}
  void print(int) {}
  void print(long) {}
  void print(unsigned long) {}
  void print(float, int = 2) {}
  void print(double, int = 2) {}
  void println(const char* = "") {}
  void println(int) {}
  void println(float, int = 2) {}
};
inline FakeSerial Serial, Serial1;
