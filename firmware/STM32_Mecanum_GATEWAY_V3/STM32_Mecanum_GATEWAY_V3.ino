#include <Arduino.h>
#include <math.h>
#include "cross_coupling.h"

// STM32 V3: Raspberry Pi UART TX/RX <-> PA10/PA9 at 115200 baud.
// ST-Link uses PA13/PA14 for SWD flashing. Runtime data remains on PA10/PA9.
// Power the board from a regulated supply; do not rely on ST-Link target sense.

#define FL_PWM PA0
#define FL_IN1 PB0
#define FL_IN2 PB1
#define FR_PWM PA1
#define FR_IN1 PB10
#define FR_IN2 PB11
#define RL_PWM PA2
#define RL_IN1 PB12
#define RL_IN2 PB13
#define RR_PWM PA3
#define RR_IN1 PB14
#define RR_IN2 PB15
#define GLOBAL_DRIVE_SIGN -1
// Configurable independently: wheel mounting/wiring can make motor-positive
// differ per corner. Laptop controller reapplies MOTORPOL4 periodically.
int motorPolarity[4] = {1, 1, 1, 1};

enum RobotMode { MODE_STOP = 0, MODE_MANUAL = 1, MODE_AUTO = 2 };
enum ControlKind { CONTROL_ANGLE_PWM, CONTROL_TWIST, CONTROL_DIRECT, CONTROL_WHEEL_RPM };
struct PIDController { float kp, ki, kd, integral, previousError; };

RobotMode robotMode = MODE_STOP;
ControlKind controlKind = CONTROL_ANGLE_PWM;
PIDController pid[4] = {{0,0,0,0,0},{0,0,0,0,0},{0,0,0,0,0},{0,0,0,0,0}};
bool pidEnabled = false, cccEnabled = true, externalSafetyStop = true, watchdogEnabled = true;
bool navPwmLimitActive = false;
int navPwmLimit = 130;
float cccGain = 0.20f;
float measuredRPM[4] = {0,0,0,0}, targetRPM[4] = {0,0,0,0};
float wheelDiameterMm = 80.0f, wheelbaseMm = 237.958f, trackWidthMm = 209.557f;
float encoderPPR = 11.0f, gearRatio = 103.0f, maxMotorRPM = 60.0f;
float commandAngle = 0.0f, commandVx = 0.0f, commandVy = 0.0f, commandWz = 0.0f;
int commandPWM = 0, directPWM[4] = {0,0,0,0}, pwmTrim[4] = {0,0,0,0}, motorPWM[4] = {0,0,0,0};
unsigned long lastControlMs = 0, lastTelemetryMs = 0, lastGatewayMs = 0, lastMeasuredRpmMs = 0;
const int MIN_DRIVE_PWM = 100;
// Wheel-speed commands bypass drivePWM() deadband when feedback is fresh.
// Compensate for the loaded motor breakaway region; Nav2 uses 120, while the
// manual controller can request a 140 floor. The selected cap remains hard.
const int NAV_ACTIVE_PWM_FLOOR = 120;
const int MANUAL_ACTIVE_PWM_FLOOR = 140;
int activePwmFloor = NAV_ACTIVE_PWM_FLOOR;
// Keep the H-bridge switching tone above the audible band. STM32F103 motor
// PWM pins PA0..PA3 are TIM2 channels; USART1 used by Serial1 is independent.
const uint32_t MOTOR_PWM_FREQUENCY_HZ = 20000;
const unsigned long RPM_FEEDBACK_TIMEOUT_MS = 250;
unsigned long watchdogTimeoutMs = 300, telemetryPeriodMs = 50;
String uartInput;
// Thoi diem nhan byte cuoi cua dong hien tai. write_line() phia Pi ghi ca
// dong + '\n' trong mot lan write, nen khoang lang >2 ms giua cac byte nghia
// la dong da bi cut (RX overflow khi sendTelemetry() chan loop). Khi do phai
// BO phan cut, neu khong no se ghep voi lenh ke tiep thanh rac va lam banh
// giat/khung. Xem servicePiUART().
unsigned long lastPiByteMs = 0;
const unsigned long PI_LINE_GAP_FLUSH_MS = 2;

String field(const String &text, int wanted) {
  int start=0,index=0;
  for(int i=0;i<=(int)text.length();++i){
    if(i==(int)text.length()||text.charAt(i)==','){
      if(index==wanted)return text.substring(start,i);start=i+1;++index;
    }
  }
  return "";
}

int wheelIndex(String value) {
  value.toUpperCase();
  if(value=="FL")return 0;if(value=="FR")return 1;if(value=="RL")return 2;if(value=="RR")return 3;
  int result=value.toInt();return(result>=0&&result<4)?result:-1;
}

int limitPWM(int value){return constrain(value,-255,255);}
int drivePWM(int value){
  value=limitPWM(value);
  if(value>0&&value<MIN_DRIVE_PWM)return MIN_DRIVE_PWM;
  if(value<0&&value>-MIN_DRIVE_PWM)return -MIN_DRIVE_PWM;
  return value;
}
float wheelRadiusM(){return wheelDiameterMm/2000.0f;}
float halfSpanM(){return(wheelbaseMm+trackWidthMm)/2000.0f;}

void resetPID(){for(int i=0;i<4;++i){pid[i].integral=0;pid[i].previousError=0;}}

void driveMotor(int pwmPin,int in1,int in2,int physicalPWM,int polarity){
  int electrical=limitPWM(physicalPWM*GLOBAL_DRIVE_SIGN*polarity);
  if(electrical>0){digitalWrite(in1,HIGH);digitalWrite(in2,LOW);analogWrite(pwmPin,electrical);}
  else if(electrical<0){digitalWrite(in1,LOW);digitalWrite(in2,HIGH);analogWrite(pwmPin,-electrical);}
  else{analogWrite(pwmPin,0);digitalWrite(in1,LOW);digitalWrite(in2,LOW);}
}
// Dynamic brake for idle wheels during active drive: ENA high + IN1=IN2 LOW
// shorts the motor terminals through the H-bridge low side.  This adds
// back-EMF braking resistance so the Mecanum roller coupling from the two
// active wheels cannot passively spin the idle wheels.  stopRobot() keeps
// the original coast (ENA low) so the robot stays pushable when STOPPED.
void brakeMotor(int pwmPin,int in1,int in2){
  digitalWrite(in1,LOW);digitalWrite(in2,LOW);analogWrite(pwmPin,255);
}

void setMotors(int fl,int fr,int rl,int rr,bool applyDeadband=true,bool brakeIdle=false){
  int raw[4]={fl,fr,rl,rr};
  int values[4];
  for(int i=0;i<4;++i){
    values[i]=applyDeadband?drivePWM(raw[i]):limitPWM(raw[i]);
    motorPWM[i]=values[i];
  }
  driveMotor(FL_PWM,FL_IN1,FL_IN2,values[0],motorPolarity[0]);
  driveMotor(FR_PWM,FR_IN1,FR_IN2,values[1],motorPolarity[1]);
  driveMotor(RL_PWM,RL_IN1,RL_IN2,values[2],motorPolarity[2]);
  driveMotor(RR_PWM,RR_IN1,RR_IN2,values[3],motorPolarity[3]);
  if(brakeIdle){
    if(values[0]==0)brakeMotor(FL_PWM,FL_IN1,FL_IN2);
    if(values[1]==0)brakeMotor(FR_PWM,FR_IN1,FR_IN2);
    if(values[2]==0)brakeMotor(RL_PWM,RL_IN1,RL_IN2);
    if(values[3]==0)brakeMotor(RR_PWM,RR_IN1,RR_IN2);
  }
}

void stopRobot(){setMotors(0,0,0,0);for(int i=0;i<4;++i)targetRPM[i]=0;}

void angleFactors(float angle,float output[4]){
  while(angle>=360)angle-=360;while(angle<0)angle+=360;
  float rad=angle*PI/180.0f,vx=cos(rad),vy=sin(rad);
  output[0]=vx+vy;output[1]=vx-vy;output[2]=vx-vy;output[3]=vx+vy;
  float peak=0;for(int i=0;i<4;++i)peak=max(peak,fabs(output[i]));
  if(peak>1)for(int i=0;i<4;++i)output[i]/=peak;
}

void twistTargets(float vx,float vy,float wz,float outputRPM[4]){
  float k=halfSpanM(),r=max(0.001f,wheelRadiusM());
  float wheelMps[4]={vx-vy-k*wz,vx+vy+k*wz,vx+vy-k*wz,vx-vy+k*wz};
  float peakRPM=0;
  for(int i=0;i<4;++i){outputRPM[i]=wheelMps[i]*60.0f/(2.0f*PI*r);peakRPM=max(peakRPM,fabs(outputRPM[i]));}
  if(peakRPM>maxMotorRPM)for(int i=0;i<4;++i)outputRPM[i]*=maxMotorRPM/peakRPM;
}

float pidCorrection(int i,float target,float measured,float dt){
  float error=target-measured;pid[i].integral=constrain(pid[i].integral+error*dt,-1500.0f,1500.0f);
  float derivative=(error-pid[i].previousError)/max(dt,0.001f);pid[i].previousError=error;
  // The gains are expressed in PWM per RPM of speed error, so the result has
  // to be scaled into the PWM domain here.  Returning the raw RPM sum made
  // the loop act as a pure P term on a mismatched unit and it oscillated
  // (measured 20 rpm targets swinging between 9 and 64 rpm).
  float rpmCorrection=pid[i].kp*error+pid[i].ki*pid[i].integral+pid[i].kd*derivative;
  float pwmCorrection=rpmCorrection/max(1.0f,maxMotorRPM)*255.0f;
  // A single wheel may not be pushed past full PWM by the loop; that only
  // makes it overshoot the target it is trying to reach.
  return constrain(pwmCorrection,-255.0f,255.0f);
}

bool linkOK(){return !watchdogEnabled || (lastGatewayMs && millis()-lastGatewayMs<=watchdogTimeoutMs);}

void motorControl(){
  unsigned long now=millis();if(now-lastControlMs<20)return;
  float dt=lastControlMs?(now-lastControlMs)/1000.0f:0.02f;lastControlMs=now;
  if(robotMode==MODE_STOP||externalSafetyStop||!linkOK()){stopRobot();return;}
  if(controlKind==CONTROL_DIRECT){
    // PWM4 is used by diagonal/manual wheel tests, where two mecanum wheels
    // are intentionally commanded to zero. Letting those motors coast allows
    // roller coupling to back-drive them in short jerks. Match the WHEELRPM
    // path: dynamically brake every zero-command wheel, including during a
    // PWM4 all-zero pause, so the previously-driven wheels cannot coast into
    // the next diagonal. STOP/safety still uses stopRobot() and coasts.
    setMotors(directPWM[0],directPWM[1],directPWM[2],directPWM[3],true,true);
    return;
  }
  if(controlKind==CONTROL_TWIST){twistTargets(commandVx,commandVy,commandWz,targetRPM);}
  else if(controlKind==CONTROL_ANGLE_PWM){
    float factor[4];angleFactors(commandAngle,factor);
    for(int i=0;i<4;++i)targetRPM[i]=factor[i]*((float)commandPWM/255.0f)*maxMotorRPM;
  }
  const bool feedbackFresh = lastMeasuredRpmMs && now-lastMeasuredRpmMs<=RPM_FEEDBACK_TIMEOUT_MS;
  const bool closedLoopActive = pidEnabled && feedbackFresh;
  // The encoder feedback arrives at 20 Hz while this loop runs at 50 Hz, so
  // the same measurement would be acted on two or three times in a row.
  // Re-using one stale sample that often makes the loop hunt: the inner
  // wheels of a mecanum arc swung between 3 and 27 rpm.  With a real PID
  // configured the loop therefore only steps when a NEW measurement
  // arrived, which matches the rate the feedback actually has.
  static unsigned long lastPidFeedbackMs = 0;
  bool pidHasGain=false;
  for(int i=0;i<4;++i) if(pid[i].kp!=0.0f||pid[i].ki!=0.0f||pid[i].kd!=0.0f) pidHasGain=true;
  if(closedLoopActive && pidHasGain){
    if(lastMeasuredRpmMs==lastPidFeedbackMs) return;  // no new feedback yet
    lastPidFeedbackMs=lastMeasuredRpmMs;
  }else{
    lastPidFeedbackMs=0;
  }
  // The cross-coupling correction and the per-wheel PID both pull the wheel
  // towards its own target, so running them together makes them fight:
  // measured 20 rpm targets swung between 9 and 64 rpm.  CCC is the only
  // speed sharing available when no PID gain is set, so it is used then and
  // skipped as soon as a real PID loop is configured.
  float cccCorrection[4] = {0,0,0,0};
  if(closedLoopActive && cccEnabled && !pidHasGain)
    crossCouplingRpmCorrection(targetRPM,measuredRPM,cccGain,cccCorrection);
  int output[4];
  for(int i=0;i<4;++i){
    float value=targetRPM[i]/max(1.0f,maxMotorRPM)*255.0f;
    if(closedLoopActive){
      if(fabsf(targetRPM[i])>=1.0f){
        value+=pidCorrection(i,targetRPM[i],measuredRPM[i],dt);
      }else{
        // A stopped wheel has no useful speed error to integrate: allowing
        // -measuredRPM to accumulate during spin-down leaves a large negative
        // integral that delays the next start. Clear it at the stop boundary
        // so the laptop does not need to reset wheels one-by-one while moving.
        pid[i].integral=0.0f;
        pid[i].previousError=0.0f;
      }
      value+=cccCorrection[i]/max(1.0f,maxMotorRPM)*255.0f;
    }
    // The trim is a per-wheel PWM offset for wheels that are actually
    // driven.  A wheel that is asked to stand still must end at exactly 0,
    // otherwise setMotors() cannot engage its dynamic brake and the wheel
    // keeps creeping (measured 2-8 rpm on the idle side of a mecanum
    // turn) because the roller coupling of the driven wheels pulls it.
    if(fabsf(targetRPM[i])>=1.0f){
      // A stored trim is a correction, not a direction command. Apply it
      // proportionally at low duty so a high-speed calibration cannot
      // overwhelm a small Nav2 target (e.g. 35 PWM base - 84 trim), and
      // never allow it to reverse the requested wheel direction.
      const float trimScale=constrain(fabsf(value)/100.0f,0.0f,1.0f);
      const float requestedSign=(targetRPM[i]>0.0f)?1.0f:-1.0f;
      value+=requestedSign*(float)pwmTrim[i]*trimScale;
      if(value*requestedSign<0.0f)value=0.0f;
    }else{
      value=0.0f;
    }
    if(navPwmLimitActive && fabsf(targetRPM[i])>=1.0f && navPwmLimit>activePwmFloor){
      // Linear RPM-to-duty feed-forward can ask below the loaded breakaway
      // threshold. Remap the nonzero request into [active floor, selected cap]
      // while retaining sign and per-wheel speed ordering.
      float requestedDuty=constrain(fabsf(value),0.0f,(float)navPwmLimit);
      float compensatedDuty=(float)activePwmFloor+
        ((float)(navPwmLimit-activePwmFloor)*requestedDuty/(float)navPwmLimit);
      value=(targetRPM[i]>0.0f)?compensatedDuty:-compensatedDuty;
    }else if(navPwmLimitActive && fabsf(targetRPM[i])>=1.0f){
      // At the floor setting there is no lower non-stalling output available.
      value=(targetRPM[i]>0.0f)?(float)navPwmLimit:-(float)navPwmLimit;
    }
    int boundedOutput=limitPWM((int)round(value));
    if(navPwmLimitActive)
      boundedOutput=constrain(boundedOutput,-navPwmLimit,navPwmLimit);
    output[i]=boundedOutput;
  }
  setMotors(output[0],output[1],output[2],output[3],!closedLoopActive,true);
}

void sendTelemetry(){
  unsigned long now=millis();if(now-lastTelemetryMs<telemetryPeriodMs)return;lastTelemetryMs=now;
  Serial1.print("{\"src\":\"stm32\",\"fw\":\"GATEWAY_V3_NAVPWM120_20K_ARMED\",\"mode\":");Serial1.print((int)robotMode);
  Serial1.print(",\"link_ok\":");Serial1.print(linkOK()?1:0);Serial1.print(",\"safety_stop\":");Serial1.print(externalSafetyStop?1:0);
  // Report the active Nav2 duty policy so the laptop can distinguish a new
  // sketch from a successful ROS command that is still running old firmware.
  Serial1.print(",\"nav_pwm_active\":");Serial1.print(navPwmLimitActive?1:0);
  Serial1.print(",\"nav_pwm_limit\":");Serial1.print(navPwmLimit);
  Serial1.print(",\"active_pwm_floor\":");Serial1.print(activePwmFloor);
  Serial1.print(",\"pwm_hz\":");Serial1.print(MOTOR_PWM_FREQUENCY_HZ);
  Serial1.print(",\"pid_enabled\":");Serial1.print(pidEnabled?1:0);Serial1.print(",\"control_kind\":");Serial1.print((int)controlKind);
  Serial1.print(",\"ccc_enabled\":");Serial1.print(cccEnabled?1:0);Serial1.print(",\"ccc_gain\":");Serial1.print(cccGain,3);
  Serial1.print(",\"command\":{\"angle\":");Serial1.print(commandAngle,1);Serial1.print(",\"base_pwm\":");Serial1.print(commandPWM);
  Serial1.print(",\"vx\":");Serial1.print(commandVx,3);Serial1.print(",\"vy\":");Serial1.print(commandVy,3);Serial1.print(",\"wz\":");Serial1.print(commandWz,3);Serial1.print('}');
  Serial1.print(",\"pwm\":[");for(int i=0;i<4;++i){if(i)Serial1.print(',');Serial1.print(motorPWM[i]);}Serial1.print(']');
  Serial1.print(",\"target_rpm\":[");for(int i=0;i<4;++i){if(i)Serial1.print(',');Serial1.print(targetRPM[i],2);}Serial1.print(']');
  Serial1.print(",\"rpm\":[");for(int i=0;i<4;++i){if(i)Serial1.print(',');Serial1.print(measuredRPM[i],2);}Serial1.print(']');
  Serial1.print(",\"trim\":[");for(int i=0;i<4;++i){if(i)Serial1.print(',');Serial1.print(pwmTrim[i]);}Serial1.print(']');
  Serial1.print(",\"pid_kp\":[");for(int i=0;i<4;++i){if(i)Serial1.print(',');Serial1.print(pid[i].kp,5);}Serial1.print(']');
  Serial1.print(",\"pid_ki\":[");for(int i=0;i<4;++i){if(i)Serial1.print(',');Serial1.print(pid[i].ki,5);}Serial1.print(']');
  Serial1.print(",\"pid_kd\":[");for(int i=0;i<4;++i){if(i)Serial1.print(',');Serial1.print(pid[i].kd,5);}Serial1.print(']');
  Serial1.print(",\"vehicle\":{\"wheel_d_mm\":");Serial1.print(wheelDiameterMm,2);Serial1.print(",\"wheelbase_mm\":");Serial1.print(wheelbaseMm,3);
  Serial1.print(",\"track_mm\":");Serial1.print(trackWidthMm,2);Serial1.print(",\"ppr\":");Serial1.print(encoderPPR,2);
  Serial1.print(",\"gear\":");Serial1.print(gearRatio,2);Serial1.print(",\"max_rpm\":");Serial1.print(maxMotorRPM,1);Serial1.println("}}");
}

bool processCommand(String command){
  command.trim();if(!command.length())return false;String name=field(command,0);name.toUpperCase();
  if(name=="HB"){lastGatewayMs=millis();return true;}
  if(name=="STOP"){navPwmLimitActive=false;robotMode=MODE_STOP;commandPWM=0;externalSafetyStop=true;controlKind=CONTROL_ANGLE_PWM;resetPID();stopRobot();lastGatewayMs=millis();return true;}
  if(name=="MODE"){
    navPwmLimitActive=false;
    String mode=field(command,1);mode.toUpperCase();robotMode=mode=="AUTO"?MODE_AUTO:(mode=="MANUAL"?MODE_MANUAL:MODE_STOP);
    commandPWM=0;commandVx=commandVy=commandWz=0;externalSafetyStop=(robotMode==MODE_STOP);controlKind=CONTROL_ANGLE_PWM;resetPID();lastGatewayMs=millis();return true;
  }
  if(name=="SAFETY"){externalSafetyStop=field(command,1).toInt()!=0;lastGatewayMs=millis();return true;}
  if(name=="MOVE"||name=="AUTO"){
    commandAngle=field(command,1).toFloat();commandPWM=constrain(field(command,2).toInt(),0,255);if(commandPWM>0&&commandPWM<MIN_DRIVE_PWM)commandPWM=MIN_DRIVE_PWM;
    robotMode=name=="AUTO"?MODE_AUTO:MODE_MANUAL;controlKind=CONTROL_ANGLE_PWM;lastGatewayMs=millis();return true;
  }
  if(name=="TWIST"){
    commandVx=field(command,1).toFloat();commandVy=field(command,2).toFloat();commandWz=field(command,3).toFloat();
    robotMode=MODE_MANUAL;controlKind=CONTROL_TWIST;lastGatewayMs=millis();return true;
  }
  if(name=="WHEELRPM"){
    String mode=field(command,1);mode.toUpperCase();
    robotMode=mode=="AUTO"?MODE_AUTO:MODE_MANUAL;
    String optionalNavLimit=field(command,6);
    navPwmLimitActive=optionalNavLimit.length()>0;
    if(navPwmLimitActive){
      // Clamp the floor to supported values and ensure the final cap cannot
      // fall below it. Older publishers omit field 7 and retain Nav2's 120.
      int requestedFloor=field(command,7).toInt();
      activePwmFloor=requestedFloor>0
        ? constrain(requestedFloor,NAV_ACTIVE_PWM_FLOOR,MANUAL_ACTIVE_PWM_FLOOR)
        : NAV_ACTIVE_PWM_FLOOR;
      navPwmLimit=constrain(optionalNavLimit.toInt(),activePwmFloor,255);
    }
    for(int i=0;i<4;++i)targetRPM[i]=constrain(field(command,i+2).toFloat(),-maxMotorRPM,maxMotorRPM);
    controlKind=CONTROL_WHEEL_RPM;lastGatewayMs=millis();return true;
  }
  if(name=="MOTORPOL4"){
    int candidate[4];
    for(int i=0;i<4;++i){candidate[i]=field(command,i+1).toInt();if(candidate[i]!=-1&&candidate[i]!=1)return false;}
    for(int i=0;i<4;++i)motorPolarity[i]=candidate[i];
    lastGatewayMs=millis();return true;
  }
  if(name=="RPM4"){for(int i=0;i<4;++i)measuredRPM[i]=field(command,i+1).toFloat();lastMeasuredRpmMs=millis();lastGatewayMs=millis();return true;}
  if(name=="PWM4"){
    navPwmLimitActive=false;
    for(int i=0;i<4;++i)directPWM[i]=constrain(field(command,i+1).toInt(),-255,255);
    robotMode=MODE_MANUAL;controlKind=CONTROL_DIRECT;pidEnabled=false;resetPID();lastGatewayMs=millis();return true;
  }
  if(name=="PIDEN"){pidEnabled=field(command,1).toInt()!=0;controlKind=CONTROL_ANGLE_PWM;resetPID();lastGatewayMs=millis();return true;}
  if(name=="CCC"){
    cccEnabled=field(command,1).toInt()!=0;
    cccGain=constrain(field(command,2).toFloat(),0.0f,1.0f);
    lastGatewayMs=millis();return true;
  }
  if(name=="PID"){
    float kp=field(command,1).toFloat(),ki=field(command,2).toFloat(),kd=field(command,3).toFloat();
    for(int i=0;i<4;++i){pid[i].kp=kp;pid[i].ki=ki;pid[i].kd=kd;}resetPID();lastGatewayMs=millis();return true;
  }
  if(name=="PIDW"){
    int i=wheelIndex(field(command,1));if(i<0)return false;pid[i].kp=field(command,2).toFloat();pid[i].ki=field(command,3).toFloat();pid[i].kd=field(command,4).toFloat();
    pid[i].integral=pid[i].previousError=0;lastGatewayMs=millis();return true;
  }
  if(name=="TRIM"){for(int i=0;i<4;++i)pwmTrim[i]=constrain(field(command,i+1).toInt(),-100,100);lastGatewayMs=millis();return true;}
  if(name=="VEH"){
    float v[6];for(int i=0;i<6;++i)v[i]=field(command,i+1).toFloat();if(v[0]>0)wheelDiameterMm=v[0];if(v[1]>0)wheelbaseMm=v[1];if(v[2]>0)trackWidthMm=v[2];
    if(v[3]>0)encoderPPR=v[3];if(v[4]>0)gearRatio=v[4];if(v[5]>0)maxMotorRPM=v[5];lastGatewayMs=millis();return true;
  }
  if(name=="WATCHDOG"){
    watchdogEnabled=field(command,1).toInt()!=0;unsigned long value=field(command,2).toInt();if(value>=200&&value<=5000)watchdogTimeoutMs=value;lastGatewayMs=millis();return true;
  }
  if(name=="TEL"){telemetryPeriodMs=constrain(field(command,1).toInt(),50,2000);lastGatewayMs=millis();return true;}
  if(name=="GETCFG"){lastTelemetryMs=0;sendTelemetry();lastGatewayMs=millis();return true;}
  return false;
}

void servicePiUART(){
  // Drop a stale partial line before appending new bytes. The Pi writes each
  // command as one contiguous write; a >2 ms gap means the previous line lost
  // bytes (USART RX overrun while sendTelemetry blocks) and must not be spliced
  // together with the next command.
  if(!Serial1.available() && uartInput.length()>0 &&
     (unsigned long)(millis()-lastPiByteMs)>PI_LINE_GAP_FLUSH_MS){
    uartInput="";
  }
  while(Serial1.available()){
    char c=(char)Serial1.read();
    lastPiByteMs=millis();
    if(c=='\n'){processCommand(uartInput);uartInput="";}else if(c!='\r'){uartInput+=c;if(uartInput.length()>240)uartInput="";}
  }
}

void setup(){
  // STM32 V3: Raspberry Pi UART TX/RX <-> PA10/PA9 at 115200 baud.
  // Must match hardware_bridge stm32_baud (robot.yaml baud: 115200).
  Serial1.begin(115200);
  const int outputs[]={FL_PWM,FR_PWM,RL_PWM,RR_PWM,FL_IN1,FL_IN2,FR_IN1,FR_IN2,RL_IN1,RL_IN2,RR_IN1,RR_IN2};
  for(unsigned int i=0;i<sizeof(outputs)/sizeof(outputs[0]);++i)pinMode(outputs[i],OUTPUT);
  // analogWriteFrequency controls the TIM2 channels used on PA0..PA3 only;
  // Serial1 is USART1 and does not share this timer.
  analogWriteFrequency(MOTOR_PWM_FREQUENCY_HZ);
  stopRobot();delay(400);Serial1.println("{\"src\":\"stm32\",\"status\":\"READY\",\"fw\":\"GATEWAY_V3_NAVPWM120_20K_ARMED\"}");
}

void loop(){servicePiUART();motorControl();sendTelemetry();}
