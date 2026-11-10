#include <Arduino.h>
#include <ESP32Servo.h>
#include <math.h>

// ESP32 V3: USB <-> Raspberry Pi. Encoders, ultrasonic sensors and autonomous planner.
// GPIO5 is deliberately unused: PA9/PA10 on STM32 belong exclusively to Raspberry Pi UART.

#define TRIG_FRONT 18
#define ECHO_FRONT 34
#define TRIG_LEFT 19
#define ECHO_LEFT 35
#define TRIG_RIGHT 21
#define ECHO_RIGHT 36
#define TRIG_REAR 17
#define ECHO_REAR 39
#define SERVO_PIN 16
#define ENC_FL_A 32
#define ENC_FL_B 33
#define ENC_FR_A 25
#define ENC_FR_B 26
#define ENC_RL_A 27
#define ENC_RL_B 14
#define ENC_RR_A 13
#define ENC_RR_B 23

enum RobotMode { MODE_STOP = 0, MODE_MANUAL = 1, MODE_AUTO = 2 };
enum SensorIndex { FRONT = 0, LEFT = 1, RIGHT = 2, REAR = 3 };
enum AutoState { AUTO_CRUISE, SCAN_LEFT_SETTLE, SCAN_LEFT_READ, SCAN_RIGHT_SETTLE,
                 SCAN_RIGHT_READ, SCAN_CENTER_SETTLE, AVOID_EXECUTE };

struct SensorConfig { float brakeCm; float stopCm; };
struct SensorState { float cm; bool valid; unsigned long lastValidMs; };

Servo scanServo;
RobotMode robotMode = MODE_STOP;
AutoState autoState = AUTO_CRUISE;
SensorConfig sensorCfg[4] = {{30, 10}, {20, 10}, {20, 10}, {25, 10}};
SensorState sensor[4] = {{0, false, 0}, {0, false, 0}, {0, false, 0}, {0, false, 0}};

volatile long encoderCount[4] = {0, 0, 0, 0};
volatile int encoderDirection[4] = {1, 1, 1, 1};
long lastEncoderCount[4] = {0, 0, 0, 0};
float rpm[4] = {0, 0, 0, 0};
float wheelDeg[4] = {0, 0, 0, 0};
float wheelM[4] = {0, 0, 0, 0};

float wheelDiameterMm = 80.0f;
float wheelbaseMm = 237.958f;
float trackWidthMm = 209.557f; // CAD wheel centres: +/-104.7785 mm
float encoderPPR = 11.0f;
float gearRatio = 50.0f;
float maxMotorRPM = 60.0f;

int servoLeft = 170, servoCenter = 90, servoRight = 10;
int autoWantedPWM = 80, minimumBrakePWM = 55;
float autoAngle = 0.0f, manualAngle = 0.0f, manualOmega = 0.0f;
int autoPWM = 0, manualPWM = 0;
String autoReason = "STOP";
float scanLeftCm = NAN, scanRightCm = NAN;
unsigned long autoStateSince = 0, avoidUntil = 0, nextRandomChange = 0;
unsigned long lastSensorMs = 0, lastEncoderMs = 0, lastTelemetryMs = 0;
unsigned long telemetryPeriodMs = 100;
const unsigned long SENSOR_PERIOD_MS = 55;
const unsigned long SENSOR_STALE_MS = 900;
const unsigned long SERVO_SETTLE_MS = 320;
String usbInput;

void IRAM_ATTR isrFL() { encoderCount[0] += digitalRead(ENC_FL_B) ? encoderDirection[0] : -encoderDirection[0]; }
void IRAM_ATTR isrFR() { encoderCount[1] += digitalRead(ENC_FR_B) ? encoderDirection[1] : -encoderDirection[1]; }
void IRAM_ATTR isrRL() { encoderCount[2] += digitalRead(ENC_RL_B) ? encoderDirection[2] : -encoderDirection[2]; }
void IRAM_ATTR isrRR() { encoderCount[3] += digitalRead(ENC_RR_B) ? encoderDirection[3] : -encoderDirection[3]; }

String field(const String &text, int wanted) {
  int start = 0, index = 0;
  for (int i = 0; i <= (int)text.length(); ++i) {
    if (i == (int)text.length() || text.charAt(i) == ',') {
      if (index == wanted) return text.substring(start, i);
      start = i + 1; ++index;
    }
  }
  return "";
}

int sensorIndex(String value) {
  value.toUpperCase();
  if (value == "FRONT" || value == "FC") return FRONT;
  if (value == "LEFT" || value == "FL") return LEFT;
  if (value == "RIGHT" || value == "FR") return RIGHT;
  if (value == "REAR") return REAR;
  int index = value.toInt();
  return (index >= 0 && index < 4) ? index : -1;
}

float readUltrasonic(int trig, int echo) {
  digitalWrite(trig, LOW); delayMicroseconds(3);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long duration = pulseIn(echo, HIGH, 18000UL);
  if (!duration) return NAN;
  float cm = duration * 0.0343f * 0.5f;
  return (cm >= 2.0f && cm <= 300.0f) ? cm : NAN;
}

void pinsForSensor(int index, int &trig, int &echo) {
  const int trigs[4] = {TRIG_FRONT, TRIG_LEFT, TRIG_RIGHT, TRIG_REAR};
  const int echoes[4] = {ECHO_FRONT, ECHO_LEFT, ECHO_RIGHT, ECHO_REAR};
  trig = trigs[index]; echo = echoes[index];
}

bool usable(int index) {
  return sensor[index].valid && sensor[index].lastValidMs &&
         millis() - sensor[index].lastValidMs <= SENSOR_STALE_MS;
}

void updateSensors() {
  static int index = 0;
  unsigned long now = millis();
  if (now - lastSensorMs < SENSOR_PERIOD_MS) return;
  lastSensorMs = now;
  bool scanning = autoState >= SCAN_LEFT_SETTLE && autoState <= SCAN_CENTER_SETTLE;
  if (index == FRONT && scanning) { index = (index + 1) % 4; return; }
  int trig, echo; pinsForSensor(index, trig, echo);
  float value = readUltrasonic(trig, echo);
  if (!isnan(value)) {
    sensor[index].cm = value; sensor[index].valid = true; sensor[index].lastValidMs = now;
  } else if (!sensor[index].lastValidMs || now - sensor[index].lastValidMs > SENSOR_STALE_MS) {
    sensor[index].valid = false;
  }
  index = (index + 1) % 4;
}

void updateEncoders() {
  unsigned long now = millis();
  if (now - lastEncoderMs < 50) return;
  if (!lastEncoderMs) { lastEncoderMs = now; return; }
  float dt = (now - lastEncoderMs) / 1000.0f; lastEncoderMs = now;
  long count[4];
  noInterrupts(); for (int i = 0; i < 4; ++i) count[i] = encoderCount[i]; interrupts();
  float cpr = max(1.0f, encoderPPR * gearRatio);
  float circumference = PI * wheelDiameterMm / 1000.0f;
  for (int i = 0; i < 4; ++i) {
    long delta = count[i] - lastEncoderCount[i]; lastEncoderCount[i] = count[i];
    rpm[i] = ((float)delta / cpr) * (60.0f / dt);
    wheelDeg[i] = (float)count[i] * 360.0f / cpr;
    wheelM[i] = (float)count[i] * circumference / cpr;
  }
}

int brakePWM(float distance, const SensorConfig &cfg, int wanted) {
  if (distance <= cfg.stopCm) return 0;
  if (distance >= cfg.brakeCm) return wanted;
  float ratio = (distance - cfg.stopCm) / max(0.1f, cfg.brakeCm - cfg.stopCm);
  return constrain((int)round(minimumBrakePWM + (wanted - minimumBrakePWM) * ratio), 0, wanted);
}

bool obstacleForDirection(float angle, float omega, int pwm) {
  if (pwm <= 0) return false;
  if (fabs(omega) > 0.05f) {
    for (int i = 0; i < 4; ++i)
      if (!usable(i) || sensor[i].cm <= sensorCfg[i].stopCm) return true;
    return false;
  }
  while (angle < 0) angle += 360; while (angle >= 360) angle -= 360;
  if (angle <= 67.5f || angle >= 292.5f) {
    if (!usable(FRONT) || sensor[FRONT].cm <= sensorCfg[FRONT].stopCm) return true;
  }
  if (angle >= 22.5f && angle <= 157.5f)
    if (!usable(RIGHT) || sensor[RIGHT].cm <= sensorCfg[RIGHT].stopCm) return true;
  if (angle >= 112.5f && angle <= 247.5f)
    if (!usable(REAR) || sensor[REAR].cm <= sensorCfg[REAR].stopCm) return true;
  if (angle >= 202.5f && angle <= 337.5f)
    if (!usable(LEFT) || sensor[LEFT].cm <= sensorCfg[LEFT].stopCm) return true;
  return false;
}

bool safetyStop() {
  if (robotMode == MODE_STOP) return true;
  if (robotMode == MODE_AUTO) return autoPWM <= 0 || obstacleForDirection(autoAngle, 0, autoPWM);
  return obstacleForDirection(manualAngle, manualOmega, manualPWM);
}

void beginScan() {
  autoPWM = 0; autoReason = "SCANNING_LEFT";
  scanLeftCm = scanRightCm = NAN;
  int randomLeft = random(max(100, servoCenter + 10), servoLeft + 1);
  scanServo.write(randomLeft); autoState = SCAN_LEFT_SETTLE; autoStateSince = millis();
}

void chooseAvoidance() {
  bool leftOK = !isnan(scanLeftCm) && scanLeftCm > sensorCfg[FRONT].stopCm;
  bool rightOK = !isnan(scanRightCm) && scanRightCm > sensorCfg[FRONT].stopCm;
  bool rearOK = usable(REAR) && sensor[REAR].cm > sensorCfg[REAR].stopCm;
  if (leftOK && (!rightOK || scanLeftCm >= scanRightCm)) {
    autoAngle = 270; autoPWM = 75; autoReason = "SCAN_LEFT";
  } else if (rightOK) {
    autoAngle = 90; autoPWM = 75; autoReason = "SCAN_RIGHT";
  } else if (rearOK) {
    autoAngle = 180; autoPWM = 65; autoReason = "REVERSE";
  } else {
    autoAngle = 0; autoPWM = 0; autoReason = "BLOCKED";
  }
  avoidUntil = millis() + 800;
  autoState = AVOID_EXECUTE;
}

void autonomousNavigation() {
  if (robotMode != MODE_AUTO) { autoState = AUTO_CRUISE; return; }
  unsigned long now = millis();
  if (autoState == SCAN_LEFT_SETTLE && now - autoStateSince >= SERVO_SETTLE_MS) {
    autoState = SCAN_LEFT_READ;
  }
  if (autoState == SCAN_LEFT_READ) {
    scanLeftCm = readUltrasonic(TRIG_FRONT, ECHO_FRONT);
    int randomRight = random(servoRight, min(80, servoCenter - 10) + 1);
    scanServo.write(randomRight); autoState = SCAN_RIGHT_SETTLE; autoStateSince = now; return;
  }
  if (autoState == SCAN_RIGHT_SETTLE && now - autoStateSince >= SERVO_SETTLE_MS) autoState = SCAN_RIGHT_READ;
  if (autoState == SCAN_RIGHT_READ) {
    scanRightCm = readUltrasonic(TRIG_FRONT, ECHO_FRONT);
    scanServo.write(servoCenter); autoState = SCAN_CENTER_SETTLE; autoStateSince = now; return;
  }
  if (autoState == SCAN_CENTER_SETTLE) {
    autoPWM = 0; autoReason = "SCANNING_CENTER";
    if (now - autoStateSince >= 220) chooseAvoidance();
    return;
  }
  if (autoState == AVOID_EXECUTE) {
    if (safetyStop()) autoPWM = 0;
    if (now < avoidUntil) return;
    autoState = AUTO_CRUISE;
  }
  if (!usable(FRONT)) { autoAngle = 0; autoPWM = 0; autoReason = "FRONT_SENSOR_ERROR"; return; }
  float front = sensor[FRONT].cm;
  if (front <= sensorCfg[FRONT].stopCm) { beginScan(); return; }
  if (usable(LEFT) && sensor[LEFT].cm <= sensorCfg[LEFT].stopCm) {
    autoAngle = 90; autoPWM = 70; autoReason = "AVOID_LEFT"; return;
  }
  if (usable(RIGHT) && sensor[RIGHT].cm <= sensorCfg[RIGHT].stopCm) {
    autoAngle = 270; autoPWM = 70; autoReason = "AVOID_RIGHT"; return;
  }
  if (front < sensorCfg[FRONT].brakeCm) {
    autoAngle = 0; autoPWM = brakePWM(front, sensorCfg[FRONT], autoWantedPWM);
    autoReason = "FRONT_BRAKE"; return;
  }
  if (usable(LEFT) && sensor[LEFT].cm < sensorCfg[LEFT].brakeCm) {
    autoAngle = 45; autoPWM = brakePWM(sensor[LEFT].cm, sensorCfg[LEFT], autoWantedPWM);
    autoReason = "LEFT_BRAKE"; return;
  }
  if (usable(RIGHT) && sensor[RIGHT].cm < sensorCfg[RIGHT].brakeCm) {
    autoAngle = 315; autoPWM = brakePWM(sensor[RIGHT].cm, sensorCfg[RIGHT], autoWantedPWM);
    autoReason = "RIGHT_BRAKE"; return;
  }
  if (now >= nextRandomChange) {
    const int choices[] = {0, 0, 0, 0, 30, 330, 45, 315};
    autoAngle = choices[random(0, 8)]; nextRandomChange = now + random(1400, 3000);
  }
  autoPWM = autoWantedPWM; autoReason = "RANDOM_SEARCH";
}

void printFloatOrNull(float value) { if (isnan(value)) Serial.print("null"); else Serial.print(value, 2); }

void sendTelemetry() {
  unsigned long now = millis(); if (now - lastTelemetryMs < telemetryPeriodMs) return; lastTelemetryMs = now;
  Serial.print("{\"src\":\"esp32\",\"mode\":"); Serial.print((int)robotMode);
  Serial.print(",\"safety_stop\":"); Serial.print(safetyStop() ? 1 : 0);
  Serial.print(",\"sensor_cm\":[");
  for (int i = 0; i < 4; ++i) { if (i) Serial.print(','); if (usable(i)) Serial.print(sensor[i].cm, 1); else Serial.print("null"); }
  Serial.print("],\"sensor_ok\":["); for (int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(usable(i)?1:0);} Serial.print(']');
  Serial.print(",\"brake_cm\":["); for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(sensorCfg[i].brakeCm,1);} Serial.print(']');
  Serial.print(",\"stop_cm\":["); for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(sensorCfg[i].stopCm,1);} Serial.print(']');
  Serial.print(",\"encoder_count\":["); for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(encoderCount[i]);} Serial.print(']');
  Serial.print(",\"rpm\":["); for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(rpm[i],2);} Serial.print(']');
  Serial.print(",\"wheel_deg\":["); for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(wheelDeg[i],2);} Serial.print(']');
  Serial.print(",\"wheel_m\":["); for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(wheelM[i],4);} Serial.print(']');
  Serial.print(",\"vehicle\":{\"wheel_d_mm\":"); Serial.print(wheelDiameterMm,2);
  Serial.print(",\"wheelbase_mm\":"); Serial.print(wheelbaseMm,3); Serial.print(",\"track_mm\":"); Serial.print(trackWidthMm,2);
  Serial.print(",\"ppr\":"); Serial.print(encoderPPR,2); Serial.print(",\"gear\":"); Serial.print(gearRatio,2);
  Serial.print(",\"max_rpm\":"); Serial.print(maxMotorRPM,1); Serial.print('}');
  Serial.print(",\"auto\":{\"angle\":"); Serial.print(autoAngle,1); Serial.print(",\"pwm\":"); Serial.print(autoPWM);
  Serial.print(",\"reason\":\""); Serial.print(autoReason); Serial.print("\",\"state\":"); Serial.print((int)autoState);
  Serial.print(",\"scan_left_cm\":"); printFloatOrNull(scanLeftCm); Serial.print(",\"scan_right_cm\":"); printFloatOrNull(scanRightCm);
  Serial.println("}}");
}

void resetEncoders() {
  noInterrupts(); for(int i=0;i<4;++i) encoderCount[i]=0; interrupts();
  for(int i=0;i<4;++i){lastEncoderCount[i]=0;rpm[i]=wheelDeg[i]=wheelM[i]=0;}
}

void processCommand(String command) {
  command.trim(); if (!command.length()) return;
  String name = field(command, 0); name.toUpperCase();
  if (name == "STOP") { robotMode=MODE_STOP; autoPWM=manualPWM=0; autoReason="STOP"; scanServo.write(servoCenter); return; }
  if (name == "MODE") {
    String value=field(command,1); value.toUpperCase();
    robotMode = value=="AUTO" ? MODE_AUTO : (value=="MANUAL" ? MODE_MANUAL : MODE_STOP);
    autoPWM=manualPWM=0; autoState=AUTO_CRUISE; nextRandomChange=0; scanServo.write(servoCenter); return;
  }
  if (name == "MANUAL") { manualAngle=field(command,1).toFloat(); manualPWM=constrain(field(command,2).toInt(),0,255); manualOmega=field(command,3).toFloat(); robotMode=MODE_MANUAL; return; }
  if (name == "AUTO_PWM") { autoWantedPWM=constrain(field(command,1).toInt(),0,255); return; }
  if (name == "AUTO_MIN") { minimumBrakePWM=constrain(field(command,1).toInt(),0,255); return; }
  if (name == "SENSOR") {
    int i=sensorIndex(field(command,1)); float brake=field(command,2).toFloat(), stop=field(command,3).toFloat();
    if(i>=0 && brake>stop && stop>=2){sensorCfg[i].brakeCm=brake;sensorCfg[i].stopCm=stop;} return;
  }
  if (name == "ENCDIR") { for(int i=0;i<4;++i) encoderDirection[i]=field(command,i+1).toInt()<0?-1:1; return; }
  if (name == "SERVO") {
    int l=field(command,1).toInt(),c=field(command,2).toInt(),r=field(command,3).toInt();
    if(l>=0&&l<=180&&c>=0&&c<=180&&r>=0&&r<=180){servoLeft=l;servoCenter=c;servoRight=r;scanServo.write(servoCenter);} return;
  }
  if (name == "VEH") {
    float v[6];for(int i=0;i<6;++i)v[i]=field(command,i+1).toFloat();
    if(v[0]>0)wheelDiameterMm=v[0];if(v[1]>0)wheelbaseMm=v[1];if(v[2]>0)trackWidthMm=v[2];
    if(v[3]>0)encoderPPR=v[3];if(v[4]>0)gearRatio=v[4];if(v[5]>0)maxMotorRPM=v[5];return;
  }
  if (name == "RESETENC") { resetEncoders(); return; }
  if (name == "TEL") { telemetryPeriodMs=constrain(field(command,1).toInt(),50,2000); return; }
  if (name == "GETCFG") { lastTelemetryMs=0; sendTelemetry(); return; }
  if (name == "TESTSCAN") { beginScan(); return; }
}

void serviceUSB() {
  while(Serial.available()) {
    char c=(char)Serial.read();
    if(c=='\n'){processCommand(usbInput);usbInput="";} else if(c!='\r'){usbInput+=c;if(usbInput.length()>220)usbInput="";}
  }
}

void setup() {
  Serial.begin(115200);
  const int trigs[4]={TRIG_FRONT,TRIG_LEFT,TRIG_RIGHT,TRIG_REAR};
  const int echoes[4]={ECHO_FRONT,ECHO_LEFT,ECHO_RIGHT,ECHO_REAR};
  for(int i=0;i<4;++i){pinMode(trigs[i],OUTPUT);digitalWrite(trigs[i],LOW);pinMode(echoes[i],INPUT);}
  const int encA[4]={ENC_FL_A,ENC_FR_A,ENC_RL_A,ENC_RR_A}; const int encB[4]={ENC_FL_B,ENC_FR_B,ENC_RL_B,ENC_RR_B};
  for(int i=0;i<4;++i){pinMode(encA[i],INPUT_PULLUP);pinMode(encB[i],INPUT_PULLUP);}
  attachInterrupt(digitalPinToInterrupt(ENC_FL_A),isrFL,RISING); attachInterrupt(digitalPinToInterrupt(ENC_FR_A),isrFR,RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RL_A),isrRL,RISING); attachInterrupt(digitalPinToInterrupt(ENC_RR_A),isrRR,RISING);
  scanServo.setPeriodHertz(50); scanServo.attach(SERVO_PIN,500,2400); scanServo.write(servoCenter);
  randomSeed(micros()); delay(600); Serial.println("{\"src\":\"esp32\",\"status\":\"READY\",\"fw\":\"GATEWAY_V3\"}");
}

void loop() {
  serviceUSB(); updateSensors(); updateEncoders(); autonomousNavigation(); sendTelemetry(); delay(1);
}
