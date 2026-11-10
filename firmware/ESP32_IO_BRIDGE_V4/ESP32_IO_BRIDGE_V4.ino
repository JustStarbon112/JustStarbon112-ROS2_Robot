#include <Arduino.h>
#include <ESP32Servo.h>
#include <math.h>
#include "encoder_filter.h"

// ESP32 V4 is I/O + an independent emergency interlock only.
// Navigation, scan decisions and odometry run on the Ubuntu laptop.
#define TRIG_FRONT 18
#define ECHO_FRONT 34
// On the assembled robot the 19/35 pair is mounted at front-right (45°)
// and the 21/36 pair at front-left (135°). Keep telemetry in the logical
// order FRONT, LEFT, RIGHT, REAR so every safety layer uses the same side.
#define TRIG_LEFT 21
#define ECHO_LEFT 36
#define TRIG_RIGHT 19
#define ECHO_RIGHT 35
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
struct SensorConfig { float brakeCm; float stopCm; };
struct SensorState { float cm; float rawCm; bool valid; unsigned long lastValidMs; };

Servo scanServo;
RobotMode robotMode = MODE_STOP;
SensorConfig sensorCfg[4] = {{45, 25}, {30, 18}, {30, 18}, {35, 20}};
SensorState sensor[4] = {
  {0, 0, false, 0}, {0, 0, false, 0},
  {0, 0, false, 0}, {0, 0, false, 0}
};
// One-point distance calibration (cm): true_distance = raw_distance + offset.
// Measured against a flat target at the user's current test distances:
// FRONT raw 14.2 -> true 15.4; LEFT raw 12.5 -> true 14.1; RIGHT 13.1 -> 12.7.
// These offsets are local calibration, not a multi-distance scale fit.
const float sensorOffsetCm[4] = {1.2f, 1.6f, -0.4f, 0.0f};
volatile long encoderCount[4] = {0, 0, 0, 0};
volatile int encoderDirection[4] = {1, 1, 1, 1};
volatile uint32_t lastEncoderEdgeUs[4] = {0, 0, 0, 0};
volatile uint32_t encoderGlitchRejected[4] = {0, 0, 0, 0};
const uint32_t ENCODER_MIN_EDGE_US = 120;
long lastEncoderCount[4] = {0, 0, 0, 0};
float rpm[4] = {0, 0, 0, 0}, wheelDeg[4] = {0, 0, 0, 0}, wheelM[4] = {0, 0, 0, 0};
// Filter only instantaneous RPM telemetry. Encoder counts and integrated wheel
// position stay untouched so filtering cannot add odometry drift or latency.
float rpmSamples[4][3] = {{0}}, rpmFiltered[4] = {0, 0, 0, 0};
uint8_t rpmSampleIndex = 0, rpmSamplesUsed = 0;
const float ENCODER_RPM_LPF_CUTOFF_HZ = 3.0f;
float wheelDiameterMm = 80.0f, wheelbaseMm = 237.958f, trackWidthMm = 209.557f;
float encoderPPR = 11.0f, gearRatio = 103.0f, maxMotorRPM = 60.0f;
// Measured x1 counts per output-wheel revolution. CPR4 can set each wheel;
// VEH updates mechanical/nameplate data without overwriting this calibration.
float encoderCountsPerWheelRev[4] = {1087.0f, 1086.0f, 1088.0f, 1086.0f};
float motionAngle = 0.0f, motionOmega = 0.0f;
int motionPWM = 0, servoLeft = 170, servoCenter = 90, servoRight = 10, servoPosition = 90;
unsigned long lastSensorMs = 0, lastEncoderMs = 0, lastTelemetryMs = 0, lastMotionHintMs = 0;
unsigned long telemetryPeriodMs = 50;
uint32_t encoderTelemetrySequence = 0;
bool lastTelemetrySafety = true, telemetrySafetyInitialized = false;
const unsigned long SENSOR_PERIOD_MS = 25, SENSOR_STALE_MS = 500, MOTION_HINT_TIMEOUT_MS = 300;
String usbInput;

void IRAM_ATTR encoderEdge(uint8_t index, uint8_t pinB){
  uint32_t now=micros();
  if((uint32_t)(now-lastEncoderEdgeUs[index])<ENCODER_MIN_EDGE_US){encoderGlitchRejected[index]++;return;}
  lastEncoderEdgeUs[index]=now;
  encoderCount[index]+=digitalRead(pinB)?encoderDirection[index]:-encoderDirection[index];
}
void IRAM_ATTR isrFL(){encoderEdge(0,ENC_FL_B);}
void IRAM_ATTR isrFR(){encoderEdge(1,ENC_FR_B);}
void IRAM_ATTR isrRL(){encoderEdge(2,ENC_RL_B);}
void IRAM_ATTR isrRR(){encoderEdge(3,ENC_RR_B);}

String field(const String &text,int wanted){
  int start=0,index=0;for(int i=0;i<=(int)text.length();++i){
    if(i==(int)text.length()||text.charAt(i)==','){if(index==wanted)return text.substring(start,i);start=i+1;++index;}
  }return "";
}
int sensorIndex(String value){value.toUpperCase();if(value=="FRONT")return FRONT;if(value=="LEFT")return LEFT;if(value=="RIGHT")return RIGHT;if(value=="REAR")return REAR;return -1;}
float readUltrasonic(int trig,int echo){
  digitalWrite(trig,LOW);delayMicroseconds(3);digitalWrite(trig,HIGH);delayMicroseconds(10);digitalWrite(trig,LOW);
  unsigned long duration=pulseIn(echo,HIGH,18000UL);if(!duration)return NAN;
  float cm=duration*0.0343f*0.5f;return(cm>=2.0f&&cm<=300.0f)?cm:NAN;
}
bool usable(int i){return sensor[i].valid&&sensor[i].lastValidMs&&millis()-sensor[i].lastValidMs<=SENSOR_STALE_MS;}

void updateSensors(){
  // Sample FRONT every other slot; it is the critical sensor while exploring.
  static int slot=0;const int schedule[6]={FRONT,LEFT,FRONT,RIGHT,FRONT,REAR};
  unsigned long now=millis();if(now-lastSensorMs<SENSOR_PERIOD_MS)return;lastSensorMs=now;int index=schedule[slot];
  const int trigs[4]={TRIG_FRONT,TRIG_LEFT,TRIG_RIGHT,TRIG_REAR};const int echoes[4]={ECHO_FRONT,ECHO_LEFT,ECHO_RIGHT,ECHO_REAR};
  float value=readUltrasonic(trigs[index],echoes[index]);
  if(!isnan(value)){
    sensor[index].rawCm=value;
    sensor[index].cm=constrain(value+sensorOffsetCm[index],2.0f,300.0f);
    sensor[index].valid=true;
    sensor[index].lastValidMs=now;
  }
  else if(!sensor[index].lastValidMs||now-sensor[index].lastValidMs>SENSOR_STALE_MS)sensor[index].valid=false;
  slot=(slot+1)%6;
}
float median3(float a, float b, float c){
  if(a>b){float t=a;a=b;b=t;} if(b>c){float t=b;b=c;c=t;} if(a>b){float t=a;a=b;b=t;}
  return b;
}
void updateEncoders(){
  unsigned long now=millis();if(now-lastEncoderMs<50)return;if(!lastEncoderMs){lastEncoderMs=now;return;}
  float dt=(now-lastEncoderMs)/1000.0f;lastEncoderMs=now;long count[4];
  noInterrupts();for(int i=0;i<4;++i)count[i]=encoderCount[i];interrupts();
  float circumference=PI*wheelDiameterMm/1000.0f;
  // Median-of-three rejects isolated count spikes; 3 Hz LPF smooths measured
  // RPM while raw counts/integrated wheel position remain untouched.
  const float alpha=encoderLpfAlpha(dt,ENCODER_RPM_LPF_CUTOFF_HZ);
  for(int i=0;i<4;++i){
    long delta=count[i]-lastEncoderCount[i];lastEncoderCount[i]=count[i];
    float cpr=max(1.0f,encoderCountsPerWheelRev[i]);
    float rawRpm=(float)delta/cpr*60.0f/dt;
    rpmSamples[i][rpmSampleIndex]=rawRpm;
    float robustRpm=rpmSamplesUsed<2?rawRpm:median3(rpmSamples[i][0],rpmSamples[i][1],rpmSamples[i][2]);
    rpmFiltered[i]+=alpha*(robustRpm-rpmFiltered[i]);rpm[i]=rpmFiltered[i];
    wheelDeg[i]=(float)count[i]*360.0f/cpr;wheelM[i]=(float)count[i]*circumference/cpr;
  }
  rpmSampleIndex=(rpmSampleIndex+1)%3;if(rpmSamplesUsed<3)++rpmSamplesUsed;
}

// This is not path planning: it is a last-resort hardware collision interlock.
bool emergencyStop(){
  if(robotMode==MODE_STOP||millis()-lastMotionHintMs>MOTION_HINT_TIMEOUT_MS||motionPWM<=0)return true;
  // Obstacle sensing intervenes only in autonomous mode. In manual mode the
  // operator has full authority and STM32 still enforces its link watchdog.
  if(robotMode==MODE_MANUAL)return false;
  // A valid close ultrasonic reading always stops. Missing directions are
  // covered by the Pi's local LiDAR interlock; do not permanently block reverse.
  if(fabs(motionOmega)>0.05f){for(int i=0;i<4;++i)if(usable(i)&&sensor[i].cm<=sensorCfg[i].stopCm)return true;return false;}
  float a=motionAngle;while(a<0)a+=360;while(a>=360)a-=360;
  if((a<=67.5f||a>=292.5f)&&usable(FRONT)&&sensor[FRONT].cm<=sensorCfg[FRONT].stopCm)return true;
  if(a>=22.5f&&a<=157.5f&&usable(RIGHT)&&sensor[RIGHT].cm<=sensorCfg[RIGHT].stopCm)return true;
  if(a>=112.5f&&a<=247.5f&&usable(REAR)&&sensor[REAR].cm<=sensorCfg[REAR].stopCm)return true;
  if(a>=202.5f&&a<=337.5f&&usable(LEFT)&&sensor[LEFT].cm<=sensorCfg[LEFT].stopCm)return true;
  return false;
}

void sendTelemetry(){
  unsigned long now=millis();bool safety=emergencyStop();
  // A safety edge bypasses the normal telemetry period so the Pi can stop STM32 immediately.
  if(telemetrySafetyInitialized&&safety==lastTelemetrySafety&&now-lastTelemetryMs<telemetryPeriodMs)return;
  lastTelemetryMs=now;lastTelemetrySafety=safety;telemetrySafetyInitialized=true;
  ++encoderTelemetrySequence;
  Serial.print("{\"src\":\"esp32\",\"fw\":\"IO_BRIDGE_V4_RT\",\"mode\":");Serial.print((int)robotMode);
  Serial.print(",\"safety_stop\":");Serial.print(safety?1:0);Serial.print(",\"servo_deg\":");Serial.print(servoPosition);
  Serial.print(",\"motion_angle\":");Serial.print(motionAngle,1);Serial.print(",\"motion_pwm\":");Serial.print(motionPWM);Serial.print(",\"motion_omega\":");Serial.print(motionOmega,3);
  Serial.print(",\"sensor_cm\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');if(usable(i))Serial.print(sensor[i].cm,1);else Serial.print("null");}Serial.print(']');
  Serial.print(",\"sensor_raw_cm\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');if(usable(i))Serial.print(sensor[i].rawCm,1);else Serial.print("null");}Serial.print(']');
  Serial.print(",\"sensor_offset_cm\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(sensorOffsetCm[i],1);}Serial.print(']');
  Serial.print(",\"sensor_ok\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(usable(i)?1:0);}Serial.print(']');
  Serial.print(",\"brake_cm\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(sensorCfg[i].brakeCm,1);}Serial.print(']');
  Serial.print(",\"stop_cm\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(sensorCfg[i].stopCm,1);}Serial.print(']');
  // Timestamp and sequence are captured with each cumulative counter sample.
  // The laptop uses them to calculate velocity across tunnel/DDS packet gaps.
  Serial.print(",\"encoder_sample_seq\":");Serial.print(encoderTelemetrySequence);
  Serial.print(",\"encoder_sample_ms\":");Serial.print((uint32_t)now);
  Serial.print(",\"encoder_count\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(encoderCount[i]);}Serial.print(']');
  Serial.print(",\"encoder_cpr\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(encoderCountsPerWheelRev[i],2);}Serial.print(']');
  Serial.print(",\"encoder_glitch_rejected\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(encoderGlitchRejected[i]);}Serial.print(']');
  Serial.print(",\"rpm\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(rpm[i],2);}Serial.print(']');
  Serial.print(",\"wheel_deg\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(wheelDeg[i],2);}Serial.print(']');
  Serial.print(",\"wheel_m\":[");for(int i=0;i<4;++i){if(i)Serial.print(',');Serial.print(wheelM[i],4);}Serial.println("]}");
}
void resetEncoders(){noInterrupts();for(int i=0;i<4;++i){encoderCount[i]=0;encoderGlitchRejected[i]=0;lastEncoderEdgeUs[i]=0;}interrupts();for(int i=0;i<4;++i){lastEncoderCount[i]=0;rpm[i]=rpmFiltered[i]=wheelDeg[i]=wheelM[i]=0;for(int j=0;j<3;++j)rpmSamples[i][j]=0;}rpmSampleIndex=0;rpmSamplesUsed=0;}

void processCommand(String command){
  command.trim();if(!command.length())return;String name=field(command,0);name.toUpperCase();
  if(name=="STOP"){robotMode=MODE_STOP;motionPWM=0;lastMotionHintMs=millis();return;}
  if(name=="MODE"){String value=field(command,1);value.toUpperCase();robotMode=value=="AUTO"?MODE_AUTO:(value=="MANUAL"?MODE_MANUAL:MODE_STOP);motionPWM=0;lastMotionHintMs=millis();return;}
  if(name=="MOTION_HINT"||name=="MANUAL"){motionAngle=field(command,1).toFloat();motionPWM=constrain(field(command,2).toInt(),0,255);motionOmega=field(command,3).toFloat();lastMotionHintMs=millis();return;}
  if(name=="SENSOR"){int i=sensorIndex(field(command,1));float brake=field(command,2).toFloat(),stop=field(command,3).toFloat();if(i>=0&&brake>stop&&stop>=2){sensorCfg[i].brakeCm=brake;sensorCfg[i].stopCm=stop;}return;}
  if(name=="SERVO"){int l=field(command,1).toInt(),c=field(command,2).toInt(),r=field(command,3).toInt();if(l>=0&&l<=180&&c>=0&&c<=180&&r>=0&&r<=180){servoLeft=l;servoCenter=c;servoRight=r;}return;}
  if(name=="SERVO_POS"){servoPosition=constrain(field(command,1).toInt(),min(servoLeft,servoRight),max(servoLeft,servoRight));scanServo.write(servoPosition);return;}
  if(name=="ENCDIR"){for(int i=0;i<4;++i)encoderDirection[i]=field(command,i+1).toInt()<0?-1:1;return;}
  if(name=="VEH"){float v[6];for(int i=0;i<6;++i)v[i]=field(command,i+1).toFloat();if(v[0]>0)wheelDiameterMm=v[0];if(v[1]>0)wheelbaseMm=v[1];if(v[2]>0)trackWidthMm=v[2];if(v[3]>0)encoderPPR=v[3];if(v[4]>0)gearRatio=v[4];if(v[5]>0)maxMotorRPM=v[5];return;}
  if(name=="CPR4"){float v[4];for(int i=0;i<4;++i)v[i]=field(command,i+1).toFloat();for(int i=0;i<4;++i)if(v[i]<50.0f||v[i]>100000.0f)return;for(int i=0;i<4;++i)encoderCountsPerWheelRev[i]=v[i];return;}
  if(name=="RESETENC"){resetEncoders();return;}if(name=="TEL"){telemetryPeriodMs=constrain(field(command,1).toInt(),50,2000);return;}if(name=="GETCFG"){lastTelemetryMs=0;sendTelemetry();}
}
void serviceUSB(){while(Serial.available()){char c=(char)Serial.read();if(c=='\n'){processCommand(usbInput);usbInput="";}else if(c!='\r'){usbInput+=c;if(usbInput.length()>220)usbInput="";}}}

void setup(){
  Serial.begin(921600);const int trigs[4]={TRIG_FRONT,TRIG_LEFT,TRIG_RIGHT,TRIG_REAR};const int echoes[4]={ECHO_FRONT,ECHO_LEFT,ECHO_RIGHT,ECHO_REAR};
  for(int i=0;i<4;++i){pinMode(trigs[i],OUTPUT);digitalWrite(trigs[i],LOW);pinMode(echoes[i],INPUT);}
  const int encA[4]={ENC_FL_A,ENC_FR_A,ENC_RL_A,ENC_RR_A};const int encB[4]={ENC_FL_B,ENC_FR_B,ENC_RL_B,ENC_RR_B};for(int i=0;i<4;++i){pinMode(encA[i],INPUT_PULLUP);pinMode(encB[i],INPUT_PULLUP);}
  attachInterrupt(digitalPinToInterrupt(ENC_FL_A),isrFL,RISING);attachInterrupt(digitalPinToInterrupt(ENC_FR_A),isrFR,RISING);attachInterrupt(digitalPinToInterrupt(ENC_RL_A),isrRL,RISING);attachInterrupt(digitalPinToInterrupt(ENC_RR_A),isrRR,RISING);
  scanServo.setPeriodHertz(50);scanServo.attach(SERVO_PIN,500,2400);scanServo.write(servoCenter);servoPosition=servoCenter;
  delay(600);Serial.println("{\"src\":\"esp32\",\"status\":\"READY\",\"fw\":\"IO_BRIDGE_V4_RT\"}");
}
void loop(){serviceUSB();updateSensors();updateEncoders();sendTelemetry();delay(1);}
