/*
  First setup, all commands sent with Newline and switch OFF unless stated:
    U : hold robot upright and still for ~2s (gravity reference + gyro bias).
    F : hold a forward lean of 15-25deg, axle level, still for ~1s.
    T : motor-test mode. Lift wheels; switch ON.
    L/R/W : left/right/both forward pulse, 300ms, test mode + switch ON only.
    WW : both wheels for 10s to measure voltage, same test conditions.
    Switch OFF. A/C flips left/right polarity if needed, then retest.
    V : confirm both motors were observed to drive forwards correctly.
    B : balance mode. S : save calibration/settings to EEPROM.
    Hold upright; switch ON; remain still near target for 0.5s to arm.
    X : immediate software stop. Physical OFF always inhibits driver STBY.
    G : repeat stationary gyro-only calibration, without changing mounting.
    ? : help/settings.
    p12, d0.8, t0.0, m0, o160 : Kp, Kd, trim(deg), minPWM, maxPWM; OFF only.
*/

#include <SoftwareWire.h>
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#if defined(__AVR__)
#include <avr/io.h>
#include <avr/wdt.h>
uint8_t savedResetCause __attribute__((section(".noinit")));
void captureResetCause(void) __attribute__((naked, used, section(".init3")));
void captureResetCause(void) {
  savedResetCause = MCUSR;
  MCUSR = 0;
  wdt_disable();
}
#else
uint8_t savedResetCause = 0;
#endif

const uint8_t SDA_PIN=2, SCL_PIN=3, SWITCH_PIN=4, LED_PIN=13;
const uint8_t LEFT_PWM=5, LEFT_IN1=7, LEFT_IN2=8;
const uint8_t RIGHT_PWM=6, RIGHT_IN1=9, RIGHT_IN2=10;
const uint32_t SAMPLE_US=10000UL, MAX_GAP_US=40000UL;
const uint8_t START_BOOST_PWM=5;
const uint32_t BUS_DEADLINE_US=8000UL, PULSE_US=300000UL, LONG_PULSE_US=10000000UL;
const uint32_t ARM_HOLD_US=500000UL;
const float TO_DEG=57.2957795f, FILTER_TAU=0.5f;
const float FALL_DEG=30.0f, ARM_DEG=5.0f, ARM_RATE=10.0f;
const uint32_t SETTINGS_MAGIC=0x53494B42UL;
const uint8_t SETTINGS_VERSION=1;

struct Vec3 { float x, y, z; };
enum Mode { TEST_MODE, BALANCE_MODE };
enum CalibrationKind { CAL_NONE, CAL_GYRO, CAL_UPRIGHT, CAL_FORWARD };

struct Settings {
  uint32_t magic;
  uint8_t version, calibrated, directionsVerified;
  int8_t leftSign, rightSign;
  uint8_t minPwm, maxPwm;
  float kp, kd, trim;
  Vec3 upright, pitchAxis;
  uint16_t checksum;
};

struct Calibration {
  CalibrationKind kind;
  uint16_t count, target;
  Vec3 sumA, sumG, minA, maxA, minG, maxG;
};

// Explicit prototypes keep Arduino's .ino preprocessing safe with custom types.
void watchdogReset();
void watchdogStart();
Vec3 add(Vec3 a, Vec3 b);
Vec3 subtract(Vec3 a, Vec3 b);
Vec3 scaled(Vec3 a, float k);
float dot(Vec3 a, Vec3 b);
Vec3 cross(Vec3 a, Vec3 b);
float lengthOf(Vec3 a);
bool normalise(Vec3 &a);
bool finiteVector(Vec3 a);
void extrema(Vec3 v, Vec3 &lo, Vec3 &hi);
bool excessiveSpan(Vec3 lo, Vec3 hi, float limit);
float boundFloat(float value, float lo, float hi);
bool switchRun();
void stopMotors();
void writeMotor(uint8_t pwm, uint8_t in1, uint8_t in2, int command);
void driveMotors(int left, int right);
void fault(const __FlashStringHelper *reason);
void rejectRunCommand(const __FlashStringHelper *reason);
bool busHealthy(uint32_t started);
bool readRegisters(uint8_t reg, uint8_t *data, uint8_t count);
bool writeRegister(uint8_t reg, uint8_t value);
bool configureRegister(uint8_t reg, uint8_t value);
bool reportMpuLines();
bool probeMpuAddress(uint8_t address);
bool initialiseMpu();
void diagnoseSlowMpu();
int16_t signed16(const uint8_t *p);
bool readMeasurements();
uint16_t settingsChecksum(const Settings &value);
bool settingsValid(const Settings &s);
void defaultSettings();
void loadSettings();
void saveSettings();
void beginCalibration(CalibrationKind kind);
void calibrationSample();
void finishCalibration();
float accelerometerAngle();
void updateAngles(float dt, bool restart);
int controlPwm(float value,int previousCommand);
void serviceSwitchAndPulse();
void controlStep(uint32_t sampleUs);
void printSettings();
void printHelp();
void formatAngle(char *destination, size_t size, float angle);
void printTelemetry(uint32_t nowMs);
void handleCommand(const char *command);
void serviceSerial();
void setup();
void loop();

SoftwareWire sensorBus(SDA_PIN, SCL_PIN, false, true);
Settings settings;
Calibration calibration;
Mode mode=TEST_MODE;
Vec3 acceleration={0,0,0}, gyro={0,0,0}, gyroBias={0,0,0};
float temperature=0, accelerationTotal=0;
float pitchRaw=0, pitchGyro=0, pitchFiltered=0, pitchRate=0;
uint8_t mpuAddress=0;
bool sensorReady=false, gyroReady=false, uprightCaptured=false;
bool anglesReady=false, clipped=false;
bool seenOff=false, previousRun=false, faultLatched=false;
bool balancing=false, armPending=false, bootGyroAttempted=false;
uint8_t pulseMask=0, testedMask=0;
uint32_t pulseStartedUs=0, pulseDurationUs=0, stableStartedUs=0;
uint32_t lastAttemptUs=0, lastSampleUs=0, lastPrintMs=0;
uint32_t lastFaultPrintMs=0, lastRejectPrintMs=0;
uint32_t goodReads=0, readErrors=0, sampleIntervalUs=0;
int motorCommand=0;
char commandBuffer[24];
uint8_t commandLength=0;
bool commandOverflow=false;

void watchdogReset() {
#if defined(__AVR__)
  wdt_reset();
#endif
}
void watchdogStart() {
#if defined(__AVR__)
  wdt_enable(WDTO_120MS);
  wdt_reset();
#endif
}

Vec3 add(Vec3 a, Vec3 b) { Vec3 r={a.x+b.x,a.y+b.y,a.z+b.z}; return r; }
Vec3 subtract(Vec3 a, Vec3 b) { Vec3 r={a.x-b.x,a.y-b.y,a.z-b.z}; return r; }
Vec3 scaled(Vec3 a, float k) { Vec3 r={a.x*k,a.y*k,a.z*k}; return r; }
float dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
Vec3 cross(Vec3 a, Vec3 b) {
  Vec3 r={a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
  return r;
}
float lengthOf(Vec3 a) { return sqrt(dot(a,a)); }
bool normalise(Vec3 &a) {
  float n=lengthOf(a);
  if (!isfinite(n) || n<0.0001f) return false;
  a=scaled(a,1.0f/n);
  return true;
}
bool finiteVector(Vec3 a) { return isfinite(a.x)&&isfinite(a.y)&&isfinite(a.z); }
void extrema(Vec3 v, Vec3 &lo, Vec3 &hi) {
  if(v.x<lo.x)lo.x=v.x;
  if(v.x>hi.x)hi.x=v.x;
  if(v.y<lo.y)lo.y=v.y;
  if(v.y>hi.y)hi.y=v.y;
  if(v.z<lo.z)lo.z=v.z;
  if(v.z>hi.z)hi.z=v.z;
}
bool excessiveSpan(Vec3 lo, Vec3 hi, float limit) {
  return hi.x-lo.x>limit || hi.y-lo.y>limit || hi.z-lo.z>limit;
}
float boundFloat(float value,float lo,float hi) {
  return value<lo ? lo : (value>hi ? hi : value);
}
bool switchRun() { return digitalRead(SWITCH_PIN)==HIGH; }

void stopMotors() {
  analogWrite(LEFT_PWM,0); analogWrite(RIGHT_PWM,0);
  digitalWrite(LEFT_IN1,LOW); digitalWrite(LEFT_IN2,LOW);
  digitalWrite(RIGHT_IN1,LOW); digitalWrite(RIGHT_IN2,LOW);
  motorCommand=0;
  digitalWrite(LED_PIN,LOW);
}
void writeMotor(uint8_t pwm,uint8_t in1,uint8_t in2,int command) {
  analogWrite(pwm,0); // Remove PWM before changing direction.
  digitalWrite(in1,command>0 ? HIGH : LOW);
  digitalWrite(in2,command<0 ? HIGH : LOW);
  int magnitude=command<0 ? -command : command;
  if(magnitude>255)magnitude=255;
  analogWrite(pwm,magnitude);
}
void driveMotors(int left,int right) {
  if(!switchRun() || faultLatched) { stopMotors(); return; }
  writeMotor(LEFT_PWM,LEFT_IN1,LEFT_IN2,left*settings.leftSign);
  writeMotor(RIGHT_PWM,RIGHT_IN1,RIGHT_IN2,right*settings.rightSign);
}
void fault(const __FlashStringHelper *reason) {
  stopMotors();
  balancing=false; armPending=false; pulseMask=0; stableStartedUs=0;
  anglesReady=false;
  uint32_t now=millis();
  if(!faultLatched && (lastFaultPrintMs==0 || (uint32_t)(now-lastFaultPrintMs)>=1000UL)) {
    Serial.print(F("FAULT: ")); Serial.println(reason);
    Serial.println(F("Switch OFF to clear; fix cause before retrying."));
    lastFaultPrintMs=now;
  }
  faultLatched=true;
}
void rejectRunCommand(const __FlashStringHelper *reason) {
  uint32_t now=millis();
  if((uint32_t)(now-lastRejectPrintMs)>=1000UL) {
    Serial.println(reason);
    lastRejectPrintMs=now;
  }
}

bool busHealthy(uint32_t started) {
  return (uint32_t)(micros()-started)<BUS_DEADLINE_US &&
         digitalRead(SDA_PIN)==HIGH && digitalRead(SCL_PIN)==HIGH;
}
bool readRegisters(uint8_t reg,uint8_t *data,uint8_t count) {
  uint32_t started=micros();
  sensorBus.beginTransmission(mpuAddress);
  sensorBus.write(reg);
  if(sensorBus.endTransmission(false)!=0 ||
     (uint32_t)(micros()-started)>=BUS_DEADLINE_US) {
    sensorBus.endTransmission(true);
    return false;
  }
  uint8_t received=sensorBus.requestFrom(mpuAddress,count);
  if(received!=count || !busHealthy(started)) {
    while(sensorBus.available())sensorBus.read();
    return false;
  }
  for(uint8_t i=0;i<count;i++)data[i]=(uint8_t)sensorBus.read();
  return true;
}
bool writeRegister(uint8_t reg,uint8_t value) {
  uint32_t started=micros();
  sensorBus.beginTransmission(mpuAddress);
  sensorBus.write(reg); sensorBus.write(value);
  uint8_t status=sensorBus.endTransmission(true);
  return status==0 && busHealthy(started);
}
bool configureRegister(uint8_t reg,uint8_t value) {
  // Called only during startup; runtime transfers never print diagnostics.
  if(!writeRegister(reg,value)) {
    Serial.print(F("MPU config WRITE failed: reg=0x")); Serial.print(reg,HEX);
    Serial.print(F(" expected=0x")); Serial.println(value,HEX);
    return false;
  }
  uint8_t actual=0;
  if(!readRegisters(reg,&actual,1)) {
    Serial.print(F("MPU config READBACK failed: reg=0x")); Serial.print(reg,HEX);
    Serial.print(F(" expected=0x")); Serial.println(value,HEX);
    return false;
  }
  if(actual!=value) {
    Serial.print(F("MPU config MISMATCH: reg=0x")); Serial.print(reg,HEX);
    Serial.print(F(" expected=0x")); Serial.print(value,HEX);
    Serial.print(F(" actual=0x")); Serial.println(actual,HEX);
    return false;
  }
  return true;
}
bool reportMpuLines() {
  uint8_t sda=digitalRead(SDA_PIN), scl=digitalRead(SCL_PIN);
  Serial.print(F("MPU lines (1=HIGH): SDA=")); Serial.print(sda);
  Serial.print(F(" SCL=")); Serial.println(scl);
  return sda==HIGH && scl==HIGH;
}
bool probeMpuAddress(uint8_t address) {
  uint32_t started=micros();
  sensorBus.beginTransmission(address);
  uint8_t status=sensorBus.endTransmission(true);
  // Capture all results before Serial output can consume the time budget.
  bool healthy=busHealthy(started);
  uint32_t elapsed=(uint32_t)(micros()-started);
  uint8_t sda=digitalRead(SDA_PIN), scl=digitalRead(SCL_PIN);
  Serial.print(F("  address=0x")); Serial.print(address,HEX);
  Serial.print(F(" status=")); Serial.print(status);
  Serial.print(F(" elapsed_us=")); Serial.print(elapsed);
  Serial.print(F(" SDA=")); Serial.print(sda);
  Serial.print(F(" SCL=")); Serial.print(scl);
  Serial.print(F(" bus_ok=")); Serial.println(healthy ? 1 : 0);
  return status==0 && healthy;
}
bool initialiseMpu() {
  digitalWrite(SDA_PIN,LOW); digitalWrite(SCL_PIN,LOW);
  pinMode(SDA_PIN,INPUT); pinMode(SCL_PIN,INPUT);
  sensorBus.begin();
  sensorBus.setClock(100000);
  sensorBus.setTimeout(2); // milliseconds per stretch wait; watchdog is backup.
  delay(10);
  Serial.println(F("MPU startup: SDA=D2, SCL=D3, 100kHz; status=0 means ACK."));
  if(!reportMpuLines()) {
    Serial.println(F("MPU FAIL: SDA or SCL held LOW before address scan."));
    return false;
  }
  uint8_t found=0;
  for(uint8_t address=0x68;address<=0x69;address++) {
    if(probeMpuAddress(address)) {mpuAddress=address;found++;}
  }
  if(found==0) {
    Serial.println(F("MPU FAIL: no healthy responder at 0x68 or 0x69."));
    return false;
  }
  if(found>1) {
    Serial.println(F("MPU FAIL: both 0x68 and 0x69 respond; expected one sensor."));
    return false;
  }
  Serial.print(F("MPU detected address=0x")); Serial.println(mpuAddress,HEX);
  uint8_t identity=0;
  if(!readRegisters(0x75,&identity,1)) {
    Serial.println(F("MPU FAIL: address responded, but WHO_AM_I read failed."));
    return false;
  }
  Serial.print(F("MPU WHO_AM_I=0x")); Serial.println(identity,HEX);
  if(identity!=0x68) {
    Serial.println(F("MPU FAIL: wrong identity; expected 0x68."));
    return false;
  }
  if(!writeRegister(0x6B,0x80)) {
    Serial.println(F("MPU FAIL: reset WRITE failed: reg=0x6B expected=0x80."));
    return false;
  }
  delay(100);
  if(!configureRegister(0x6B,0x01))return false;
  delay(100);
  if(!configureRegister(0x6C,0x00) ||
     !configureRegister(0x1A,0x03) || // DLPF ~42Hz gyro, ~44Hz accel.
     !configureRegister(0x19,0x09) || // 100Hz sensor output.
     !configureRegister(0x1B,0x08) || // Gyro +/-500deg/s: 65.5 counts/(deg/s).
     !configureRegister(0x1C,0x00))return false; // Accel +/-2g.
  delay(100);
  Serial.println(F("MPU READY: identity and configuration verified at 100kHz."));
  return true;
}
void diagnoseSlowMpu() {
  // Failure-only comparison: at most two address probes and one identity read.
  // It never resets/configures the sensor or changes sensorReady.
  Serial.println(F("20kHz comparison DIAGNOSTIC ONLY; motors remain disabled."));
  if(!reportMpuLines()) {
    Serial.println(F("20kHz probe skipped: SDA or SCL held LOW."));
    return;
  }
  uint8_t savedAddress=mpuAddress;
  sensorBus.setClock(20000); // Keep the normal 8ms deadline / 2ms stretch timeout.
  uint8_t found=0, diagnosticAddress=0;
  for(uint8_t address=0x68;address<=0x69;address++) {
    if(digitalRead(SDA_PIN)==LOW || digitalRead(SCL_PIN)==LOW) {
      Serial.println(F("20kHz remaining probes skipped: bus now held LOW."));
      break;
    }
    if(probeMpuAddress(address)) {diagnosticAddress=address;found++;}
  }
  if(found==1) {
    if(digitalRead(SDA_PIN)==LOW || digitalRead(SCL_PIN)==LOW) {
      Serial.println(F("20kHz WHO_AM_I skipped: bus held LOW."));
    } else {
      mpuAddress=diagnosticAddress;
      uint8_t identity=0;
      if(!readRegisters(0x75,&identity,1)) {
        Serial.println(F("20kHz WHO_AM_I read failed."));
      } else {
        Serial.print(F("20kHz WHO_AM_I=0x")); Serial.print(identity,HEX);
        Serial.println(identity==0x68 ? F(" (expected identity).") :
                                       F(" (WRONG identity; expected 0x68)."));
      }
    }
  } else if(found==0) {
    Serial.println(F("20kHz: no healthy responder found."));
  } else {
    Serial.println(F("20kHz: both addresses respond; identity probe skipped."));
  }
  sensorBus.setClock(100000);
  mpuAddress=savedAddress;
  Serial.println(F("Diagnostic ended; 100kHz restored. Setup still FAILED."));
}
int16_t signed16(const uint8_t *p) {
  return (int16_t)(((uint16_t)p[0]<<8)|p[1]);
}
bool readMeasurements() {
  uint8_t power=0, data[14];
  if(!readRegisters(0x6B,&power,1) || power!=0x01 ||
     !readRegisters(0x3B,data,14))return false;
  int16_t a[3]={signed16(data),signed16(data+2),signed16(data+4)};
  int16_t g[3]={signed16(data+8),signed16(data+10),signed16(data+12)};
  acceleration.x=a[0]/16384.0f;
  acceleration.y=a[1]/16384.0f;
  acceleration.z=a[2]/16384.0f;
  gyro.x=g[0]/65.5f; gyro.y=g[1]/65.5f; gyro.z=g[2]/65.5f;
  temperature=signed16(data+6)/340.0f+36.53f;
  accelerationTotal=lengthOf(acceleration);
  clipped=false;
  for(uint8_t i=0;i<3;i++) {
    if(a[i]>32700 || a[i]<-32700 || g[i]>32700 || g[i]<-32700)clipped=true;
  }
  goodReads++;
  return true;
}

uint16_t settingsChecksum(const Settings &value) {
  const uint8_t *bytes=(const uint8_t *)&value;
  uint16_t crc=0xFFFF;
  for(size_t i=0;i<offsetof(Settings,checksum);i++) {
    crc^=bytes[i];
    for(uint8_t bit=0;bit<8;bit++)crc=(crc&1) ? (crc>>1)^0xA001 : crc>>1;
  }
  return crc;
}
bool settingsValid(const Settings &s) {
  if(s.magic!=SETTINGS_MAGIC || s.version!=SETTINGS_VERSION ||
     s.checksum!=settingsChecksum(s) || s.calibrated!=1 ||
     s.directionsVerified>1 ||
     (s.leftSign!=1 && s.leftSign!=-1) ||
     (s.rightSign!=1 && s.rightSign!=-1))return false;
  if(!isfinite(s.kp)||!isfinite(s.kd)||!isfinite(s.trim) ||
     s.kp<0 || s.kp>60 || s.kd<0 || s.kd>5 ||
     fabs(s.trim)>5 || s.minPwm>90 || s.maxPwm<40 ||
     s.minPwm>s.maxPwm)return false;
  return finiteVector(s.upright) && finiteVector(s.pitchAxis) &&
         fabs(lengthOf(s.upright)-1.0f)<0.02f &&
         fabs(lengthOf(s.pitchAxis)-1.0f)<0.02f &&
         fabs(dot(s.upright,s.pitchAxis))<0.02f;
}
void defaultSettings() {
  memset(&settings,0,sizeof(settings));
  settings.magic=SETTINGS_MAGIC; settings.version=SETTINGS_VERSION;
  settings.leftSign=1; settings.rightSign=1;
  settings.kp=12.0f; settings.kd=0.8f; settings.trim=0;
  settings.minPwm=0; settings.maxPwm=160;
}
void loadSettings() {
  EEPROM.get(0,settings);
  if(!settingsValid(settings)) {
    defaultSettings();
    mode=TEST_MODE;
    Serial.println(F("No valid saved setup. Use U, F, then motor tests."));
  } else {
    uprightCaptured=true;
    mode=settings.directionsVerified ? BALANCE_MODE : TEST_MODE;
    Serial.println(F("Saved mounting and settings loaded."));
  }
}
void saveSettings() {
  if(switchRun() || calibration.kind!=CAL_NONE || !settings.calibrated) {
    Serial.println(F("Save requires switch OFF and completed U/F calibration."));
    return;
  }
  settings.checksum=settingsChecksum(settings);
  const uint8_t *bytes=(const uint8_t *)&settings;
  for(size_t i=0;i<sizeof(settings);i++) {
    watchdogReset();
    EEPROM.update((int)i,bytes[i]);
  }
  Serial.println(F("SAVED. Each boot still needs OFF and stationary gyro calibration."));
}

void beginCalibration(CalibrationKind kind) {
  if(switchRun() || !sensorReady || calibration.kind!=CAL_NONE) {
    Serial.println(F("Calibration requires OFF, a working sensor, and no other calibration."));
    return;
  }
  if(kind==CAL_FORWARD && !uprightCaptured) {
    Serial.println(F("Do U upright calibration first.")); return;
  }
  stopMotors(); balancing=false; armPending=false; anglesReady=false;
  memset(&calibration,0,sizeof(calibration));
  calibration.kind=kind;
  calibration.target=kind==CAL_FORWARD ? 100 : 200;
  if(kind==CAL_UPRIGHT) {
    settings.calibrated=0; settings.directionsVerified=0;
    uprightCaptured=false; testedMask=0;
  }
  if(kind==CAL_FORWARD) {
    settings.calibrated=0; settings.directionsVerified=0; testedMask=0;
  }
  if(kind!=CAL_FORWARD)gyroReady=false;
  bootGyroAttempted=true;
  Serial.println(kind==CAL_FORWARD
    ? F("CAL F: hold forward lean 15-25deg STILL, axle level, about 1s.")
    : (kind==CAL_UPRIGHT
       ? F("CAL U: hold intended UPRIGHT position STILL, about 2s.")
       : F("CAL G: leave robot STILL in any position, about 2s.")));
}
void calibrationSample() {
  if(calibration.kind==CAL_NONE)return;
  if(switchRun() || clipped || accelerationTotal<0.75f || accelerationTotal>1.25f) {
    calibration.kind=CAL_NONE;
    fault(F("Calibration interrupted or acceleration not near 1g. Retry OFF."));
    return;
  }
  if(calibration.count==0) {
    calibration.minA=calibration.maxA=acceleration;
    calibration.minG=calibration.maxG=gyro;
  }
  extrema(acceleration,calibration.minA,calibration.maxA);
  extrema(gyro,calibration.minG,calibration.maxG);
  calibration.sumA=add(calibration.sumA,acceleration);
  calibration.sumG=add(calibration.sumG,gyro);
  calibration.count++;
  if(excessiveSpan(calibration.minA,calibration.maxA,0.10f) ||
     excessiveSpan(calibration.minG,calibration.maxG,6.0f)) {
    calibration.kind=CAL_NONE;
    fault(F("Movement during calibration. Support robot steadily; retry."));
    return;
  }
  if(calibration.count>=calibration.target)finishCalibration();
}
void finishCalibration() {
  CalibrationKind completed=calibration.kind;
  calibration.kind=CAL_NONE;
  Vec3 meanA=scaled(calibration.sumA,1.0f/calibration.count);
  Vec3 meanG=scaled(calibration.sumG,1.0f/calibration.count);
  if(!normalise(meanA)) {fault(F("Invalid gravity reference."));return;}
  if(completed!=CAL_FORWARD) {
    gyroBias=meanG; gyroReady=true;
    Serial.print(F("Gyro bias [deg/s] X=")); Serial.print(gyroBias.x,3);
    Serial.print(F(" Y=")); Serial.print(gyroBias.y,3);
    Serial.print(F(" Z=")); Serial.println(gyroBias.z,3);
  }
  if(completed==CAL_UPRIGHT) {
    settings.upright=meanA; uprightCaptured=true;
    Serial.println(F("UPRIGHT captured. Now hold a forward lean and send F."));
  } else if(completed==CAL_FORWARD) {
    float separation=acos(boundFloat(dot(meanA,settings.upright),-1,1))*TO_DEG;
    if(separation<10.0f || separation>35.0f) {
      Serial.print(F("Forward lean was ")); Serial.print(separation,1);
      Serial.println(F("deg. Need 10-35deg; aim 15-25deg, then retry F."));
      return;
    }
    settings.pitchAxis=cross(meanA,settings.upright);
    if(!normalise(settings.pitchAxis)) {fault(F("Pitch axis calculation failed."));return;}
    settings.calibrated=1;
    Serial.print(F("MOUNT CALIBRATED. Forward lean=")); Serial.print(separation,1);
    Serial.println(F("deg. Return upright; confirm raw pitch near zero."));
    Serial.println(F("Next: T, lifted-wheel L/R tests; OFF, V, B, S."));
  } else Serial.println(F("GYRO READY."));
  anglesReady=false;
}

float accelerometerAngle() {
  return atan2(dot(settings.pitchAxis,cross(acceleration,settings.upright)),
               dot(acceleration,settings.upright))*TO_DEG;
}
void updateAngles(float dt,bool restart) {
  if(!settings.calibrated || !gyroReady) {anglesReady=false;return;}
  pitchRaw=accelerometerAngle();
  pitchRate=dot(settings.pitchAxis,subtract(gyro,gyroBias));
  if(restart || !anglesReady) {
    pitchGyro=pitchFiltered=pitchRaw; anglesReady=true;
  } else {
    pitchGyro+=pitchRate*dt;
    float predicted=pitchFiltered+pitchRate*dt;
    float difference=pitchRaw-predicted;
    // Shortest angular correction; active balance remains far from +/-180deg.
    while(difference>180.0f)difference-=360.0f;
    while(difference< -180.0f)difference+=360.0f;
    float alpha=FILTER_TAU/(FILTER_TAU+dt);
    pitchFiltered=predicted+(1.0f-alpha)*difference;
    while(pitchFiltered>180.0f)pitchFiltered-=360.0f;
    while(pitchFiltered< -180.0f)pitchFiltered+=360.0f;
  }
}
int controlPwm(float value,int previousCommand) {
  if(fabs(value)<2.0f)return 0;
  float magnitude=fabs(value)+settings.minPwm;
  // Boost only the first control cycle after a stop or reversal. m0 disables it.
  bool starting=previousCommand==0 || (value<0)!=(previousCommand<0);
  if(starting && settings.minPwm>0)magnitude+=START_BOOST_PWM;
  magnitude=boundFloat(magnitude,0,settings.maxPwm);
  int output=(int)(magnitude+0.5f);
  return value<0 ? -output : output;
}

void serviceSwitchAndPulse() {
  bool run=switchRun();
  if(!run) {
    stopMotors();
    seenOff=true; balancing=false; armPending=false;
    stableStartedUs=0; pulseMask=0;
    if(faultLatched) {faultLatched=false;anglesReady=false;}
  } else if(!previousRun) {
    if(calibration.kind!=CAL_NONE) {
      calibration.kind=CAL_NONE;
      fault(F("Switch ON during calibration. Retry with switch OFF."));
    } else if(!seenOff || !gyroReady || !sensorReady) {
      fault(F("Need switch OFF and successful startup gyro calibration."));
    } else if(mode==BALANCE_MODE) {
      if(!settings.calibrated || !settings.directionsVerified) {
        fault(F("Need U/F calibration and verified motor directions."));
      } else {
        armPending=true; stableStartedUs=0;
        Serial.println(F("ARMING: hold within 5deg of target and still for 0.5s."));
      }
    } else Serial.println(F("TEST enabled: L/R/W gives a 300ms pulse, WW gives 10s."));
  }
  previousRun=run;
  if(pulseMask && (uint32_t)(micros()-pulseStartedUs)>=pulseDurationUs) {
    uint8_t completed=pulseMask;
    stopMotors(); pulseMask=0; testedMask|=completed;
    Serial.println(F("Pulse done. Observe direction, then switch OFF."));
  }
}

void controlStep(uint32_t sampleUs) {
  sampleIntervalUs=lastSampleUs ? (uint32_t)(sampleUs-lastSampleUs) : SAMPLE_US;
  bool gap=sampleIntervalUs>MAX_GAP_US;
  // Check every ON state, including a test pulse that expired just after I2C.
  bool active=switchRun();
  if(active && (gap || clipped)) {
    lastSampleUs=sampleUs;
    fault(gap ? F("Control update gap exceeded 40ms.") : F("Sensor range clipped."));
    return;
  }
  if(active && faultLatched) {lastSampleUs=sampleUs;return;}
  updateAngles(sampleIntervalUs*0.000001f,gap);
  lastSampleUs=sampleUs;
  if(!switchRun() || faultLatched || mode!=BALANCE_MODE)return;
  if(!anglesReady) {fault(F("Angle estimate unavailable."));return;}
  float error=pitchFiltered-settings.trim;
  if(!isfinite(error)||!isfinite(pitchRate)) {fault(F("Invalid angle/rate."));return;}
  if(balancing && fabs(error)>FALL_DEG) {
    fault(F("Tilt exceeded 30deg.")); return;
  }
  if(armPending) {
    if(fabs(error)<ARM_DEG && fabs(pitchRate)<ARM_RATE &&
       accelerationTotal>0.8f && accelerationTotal<1.2f) {
      if(stableStartedUs==0)stableStartedUs=sampleUs;
      if((uint32_t)(sampleUs-stableStartedUs)>=ARM_HOLD_US) {
        armPending=false; balancing=true;
        // No blocking status text here; active telemetry reports the state.
      }
    } else stableStartedUs=0;
  }
  if(balancing) {
    motorCommand=controlPwm(settings.kp*error+settings.kd*pitchRate,motorCommand);
    driveMotors(motorCommand,motorCommand);
    digitalWrite(LED_PIN,HIGH);
  }
}

void printSettings() {
  Serial.print(F("Mode=")); Serial.print(mode==TEST_MODE ? F("TEST") : F("BALANCE"));
  Serial.print(F(" mount=")); Serial.print(settings.calibrated);
  Serial.print(F(" verified=")); Serial.print(settings.directionsVerified);
  Serial.print(F(" gyroReady=")); Serial.println(gyroReady);
  Serial.print(F("p=")); Serial.print(settings.kp,2);
  Serial.print(F(" d=")); Serial.print(settings.kd,2);
  Serial.print(F(" t=")); Serial.print(settings.trim,2);
  Serial.print(F(" m=")); Serial.print(settings.minPwm);
  Serial.print(F(" o=")); Serial.println(settings.maxPwm);
  Serial.print(F("Motor signs left=")); Serial.print(settings.leftSign);
  Serial.print(F(" right=")); Serial.println(settings.rightSign);
  Serial.print(F("Pitch axis X=")); Serial.print(settings.pitchAxis.x,3);
  Serial.print(F(" Y=")); Serial.print(settings.pitchAxis.y,3);
  Serial.print(F(" Z=")); Serial.println(settings.pitchAxis.z,3);
}
void printHelp() {
  watchdogReset();
  Serial.println(F(
    "Commands: one per line; Serial Monitor 115200, Newline.\n"
    "OFF: U=upright+gyro(2s), F=forward lean(1s), G=gyro only(2s).\n"
    "OFF: T=test mode; B=balance mode; A/C=flip left/right motor.\n"
    "TEST+ON: L/R/W=left/right/both forward pulse(300ms).\n"
    "TEST+ON: WW=both wheels for 10s to measure voltage.\n"
    "OFF: V=confirm observed motor directions; S=save; ?=help.\n"
    "OFF parameters: p0..60 Kp, d0..5 Kd, t-5..5 trim(deg),\n"
    "m0..90 minPWM, o40..255 maxPWM. Examples: p12 d0.8 t-0.2.\n"
    "X=stop; physical OFF inhibits motors. Each fault needs OFF.\n"
    "Balance arms only near upright after a new OFF->ON transition.\n"
    "Active telemetry: R/G/F=raw/gyro/filtered degrees; U=PWM."));
  watchdogReset();
  printSettings();
}

void formatAngle(char *destination,size_t size,float angle) {
  angle=boundFloat(angle,-999.9f,999.9f);
  long value=(long)(fabs(angle)*10.0f+0.5f);
  snprintf(destination,size,"%s%ld.%ld",angle<0 ? "-" : "",value/10,value%10);
}
void printTelemetry(uint32_t nowMs) {
  if((uint32_t)(nowMs-lastPrintMs)<250UL)return;
  lastPrintMs=nowMs;
  if(switchRun()) {
    if(!anglesReady)return;
    char a[9],g[9],f[9],line[64];
    formatAngle(a,sizeof(a),pitchRaw);
    formatAngle(g,sizeof(g),pitchGyro);
    formatAngle(f,sizeof(f),pitchFiltered);
    char state=faultLatched ? '!' : (balancing ? 'B' : (armPending ? 'A' : 'T'));
    int n=snprintf(line,sizeof(line),"%c R:%s G:%s F:%s U:%d dt:%lu\n",
                   state,a,g,f,motorCommand,(unsigned long)(sampleIntervalUs/1000UL));
    if(n>0 && n<(int)sizeof(line) && Serial.availableForWrite()>=n)
      Serial.write((const uint8_t *)line,(size_t)n);
    return;
  }
  Serial.print(F("A[g] X=")); Serial.print(acceleration.x,3);
  Serial.print(F(" Y=")); Serial.print(acceleration.y,3);
  Serial.print(F(" Z=")); Serial.print(acceleration.z,3);
  Serial.print(F(" |A|=")); Serial.print(accelerationTotal,3);
  Serial.print(F(" G[deg/s] X=")); Serial.print(gyro.x,2);
  Serial.print(F(" Y=")); Serial.print(gyro.y,2);
  Serial.print(F(" Z=")); Serial.print(gyro.z,2);
  Serial.print(F(" T[C]=")); Serial.print(temperature,1);
  Serial.print(F(" reads=")); Serial.print(goodReads);
  Serial.print(F(" errors=")); Serial.print(readErrors);
  if(anglesReady) {
    Serial.print(F(" PitchRaw[deg]=")); Serial.print(pitchRaw,2);
    Serial.print(F(" PitchGyro[deg]=")); Serial.print(pitchGyro,2);
    Serial.print(F(" PitchFiltered[deg]=")); Serial.println(pitchFiltered,2);
  } else Serial.println(F(" Pitch=uncalibrated"));
}

void handleCommand(const char *command) {
  if(!command[0])return;
  char c=command[0];
  if(c=='X' && command[1]==0) {fault(F("Serial stop."));return;}
  bool longPulse=c=='W' && command[1]=='W' && command[2]==0;
  if(longPulse || ((c=='L'||c=='R'||c=='W') && command[1]==0)) {
    if(mode!=TEST_MODE || !switchRun() || faultLatched || !gyroReady ||
       !sensorReady || pulseMask || calibration.kind!=CAL_NONE ||
       (uint32_t)(micros()-lastSampleUs)>MAX_GAP_US) {
      if(switchRun())rejectRunCommand(F("Pulse rejected: need TEST, ready gyro, no fault/pulse."));
      else Serial.println(F("Pulse needs TEST+ON and a fresh calibrated gyro."));
      return;
    }
    pulseMask=c=='L' ? 1 : (c=='R' ? 2 : 3);
    pulseDurationUs=longPulse ? LONG_PULSE_US : PULSE_US;
    pulseStartedUs=micros();
    int pwm=settings.maxPwm<90 ? settings.maxPwm : 90;
    motorCommand=pwm;
    driveMotors((pulseMask&1) ? pwm : 0,(pulseMask&2) ? pwm : 0);
    return;
  }
  if(switchRun()) {
    rejectRunCommand(F("Switch OFF before setup/settings commands."));
    return;
  }
  if(calibration.kind!=CAL_NONE) {
    Serial.println(F("Calibration in progress. Keep still."));return;
  }
  if(command[1]==0) {
    switch(c) {
      case 'G':beginCalibration(CAL_GYRO);return;
      case 'U':beginCalibration(CAL_UPRIGHT);return;
      case 'F':beginCalibration(CAL_FORWARD);return;
      case 'T':mode=TEST_MODE;Serial.println(F("TEST mode. Lift wheels before ON and L/R/W/WW."));return;
      case 'B':
        if(!settings.calibrated || !settings.directionsVerified || !gyroReady)
          Serial.println(F("Need U/F, gyro calibration, and verified directions (V)."));
        else {mode=BALANCE_MODE;Serial.println(F("BALANCE mode. Hold upright; switch ON to arm."));}
        return;
      case 'A':settings.leftSign=-settings.leftSign;settings.directionsVerified=0;testedMask=0;printSettings();return;
      case 'C':settings.rightSign=-settings.rightSign;settings.directionsVerified=0;testedMask=0;printSettings();return;
      case 'V':
        if(settings.calibrated && (testedMask&3)==3) {
          settings.directionsVerified=1;
          Serial.println(F("Directions marked VERIFIED by you. B selects balance; S saves."));
        } else Serial.println(F("Complete U/F and both motor pulses before confirming with V."));
        return;
      case 'S':saveSettings();return;
      case '?':printHelp();return;
      default:break;
    }
  }
  if(c=='p'||c=='d'||c=='t'||c=='m'||c=='o') {
    char *end;
    float value=(float)strtod(command+1,&end);
    while(*end==' '||*end=='\t')end++;
    if(end==command+1 || *end!=0 || !isfinite(value)) {
      Serial.println(F("Use one number, e.g. p12.0"));return;
    }
    bool valid=false;
    if(c=='p' && value>=0 && value<=60) {settings.kp=value;valid=true;}
    if(c=='d' && value>=0 && value<=5) {settings.kd=value;valid=true;}
    if(c=='t' && value>=-5 && value<=5) {settings.trim=value;valid=true;}
    if(c=='m' && value>=0 && value<=90 && value<=settings.maxPwm) {
      settings.minPwm=(uint8_t)value;valid=true;
    }
    if(c=='o' && value>=40 && value<=255 && value>=settings.minPwm) {
      settings.maxPwm=(uint8_t)value;valid=true;
    }
    if(valid) {printSettings();Serial.println(F("Changed in RAM. S saves settings."));}
    else Serial.println(F("Value outside allowed range; send ? for limits."));
    return;
  }
  Serial.println(F("Unknown command. Send ? with switch OFF."));
}
void serviceSerial() {
  uint8_t budget=32;
  while(budget-- && Serial.available()) {
    char c=(char)Serial.read();
    if(c=='\r'||c=='\n') {
      if(commandOverflow) {
        if(switchRun())rejectRunCommand(F("Command too long; ignored."));
        else Serial.println(F("Command too long; ignored."));
      }
      else {commandBuffer[commandLength]=0;handleCommand(commandBuffer);}
      commandLength=0;commandOverflow=false;
    } else if(c>=32 && c<=126) {
      if(commandLength<sizeof(commandBuffer)-1)commandBuffer[commandLength++]=c;
      else commandOverflow=true;
    }
  }
}

void setup() {
  // Motor outputs inactive before Serial, sensors or EEPROM.
  digitalWrite(LEFT_PWM,LOW); digitalWrite(RIGHT_PWM,LOW);
  digitalWrite(LEFT_IN1,LOW); digitalWrite(LEFT_IN2,LOW);
  digitalWrite(RIGHT_IN1,LOW); digitalWrite(RIGHT_IN2,LOW);
  pinMode(LEFT_PWM,OUTPUT); pinMode(RIGHT_PWM,OUTPUT);
  pinMode(LEFT_IN1,OUTPUT); pinMode(LEFT_IN2,OUTPUT);
  pinMode(RIGHT_IN1,OUTPUT); pinMode(RIGHT_IN2,OUTPUT);
  digitalWrite(SWITCH_PIN,LOW); pinMode(SWITCH_PIN,INPUT); // Never OUTPUT/pull-up.
  pinMode(LED_PIN,OUTPUT);
  stopMotors();
  Serial.begin(115200);
  delay(600);
  Serial.println(F("\nSIK BALANCER: switch OFF, robot STILL for startup calibration."));
#if defined(__AVR__)
  if(savedResetCause&_BV(WDRF))
    Serial.println(F("WATCHDOG RESET: previous execution blocked. Check I2C/wiring."));
  if(savedResetCause&_BV(BORF))
    Serial.println(F("BROWNOUT RESET: check battery and power connections."));
#endif
  loadSettings();
  sensorReady=initialiseMpu();
  if(!sensorReady) {
    fault(F("MPU setup failed. Check sensor connections; RESET after fixing."));
    diagnoseSlowMpu();
  }
  previousRun=switchRun();
  printHelp();
  lastAttemptUs=micros();
  watchdogStart();
}

void loop() {
  watchdogReset();
  serviceSwitchAndPulse();
  serviceSerial();
  serviceSwitchAndPulse(); // Serial X or switch changes must take effect promptly.
  if(!sensorReady)return;

  if(!gyroReady && !bootGyroAttempted && !switchRun() && calibration.kind==CAL_NONE)
    beginCalibration(CAL_GYRO);

  uint32_t nowUs=micros();
  if((uint32_t)(nowUs-lastAttemptUs)<SAMPLE_US)return;
  lastAttemptUs=nowUs;
  if(!readMeasurements()) {
    readErrors++;
    calibration.kind=CAL_NONE;
    fault(F("Sensor read failed or sensor reset. Check power/I2C."));
    return;
  }
  uint32_t sampleUs=micros();
  // Service physical OFF and test pulse expiration immediately after I2C.
  serviceSwitchAndPulse();
  calibrationSample();
  controlStep(sampleUs);
  printTelemetry(millis());
}

