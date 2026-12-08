#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <SPIFFS.h>
#include <Wire.h>
#include <ESP32Servo.h>

// ================= WIFI =================
const char* ssid = "No Internet";
const char* password = "password";
AsyncWebServer server(80);

// ================= PID GAINS =================
float PRateRoll = 0.72, IRateRoll = 0.7, DRateRoll = 0.0085;
float PRatePitch = PRateRoll, IRatePitch = IRateRoll, DRatePitch = DRateRoll;
float PRateYaw = 3, IRateYaw = 2, DRateYaw = 0;

float PAngleRoll = 2, IAngleRoll = 0, DAngleRoll = 0;
float PAnglePitch = 2, IAnglePitch = 0, DAnglePitch = 0;

// ================= TIMING =================
float t = 0.004;
uint32_t LoopTimer;

// ================= IMU =================
float RateRoll, RatePitch, RateYaw;
float AccX, AccY, AccZ;
float AngleRoll, AnglePitch;

float KalmanAngleRoll=0, KalmanUncertaintyRoll=4;
float KalmanAnglePitch=0, KalmanUncertaintyPitch=4;

// Calibration
float RateCalibrationRoll=0.26;
float RateCalibrationPitch=-0.74;
float RateCalibrationYaw=-2.14;
float AccXCalibration=0.02;
float AccYCalibration=0.01;
float AccZCalibration=-0.07;

// ================= RECEIVER =================
volatile int ReceiverValue[6];
const int ch1=36, ch2=39, ch3=34, ch4=35, ch5=32, ch6=33;

// ================= MOTORS =================
Servo mot1, mot2, mot3, mot4;
int ThrottleIdle = 1150;
int ThrottleCutOff = 1000;

// ================= PID VARIABLES =================
float InputRoll, InputPitch, InputYaw, InputThrottle;
float DesiredRateRoll, DesiredRatePitch, DesiredRateYaw;
float PrevErrorRoll=0, PrevErrorPitch=0, PrevErrorYaw=0;
float PrevIRoll=0, PrevIPitch=0, PrevIYaw=0;

// ================= IMU FUNCTION =================
void readIMU() {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission();
  Wire.requestFrom(0x68,6);

  int16_t AccXLSB = Wire.read()<<8 | Wire.read();
  int16_t AccYLSB = Wire.read()<<8 | Wire.read();
  int16_t AccZLSB = Wire.read()<<8 | Wire.read();

  Wire.beginTransmission(0x68);
  Wire.write(0x43);
  Wire.endTransmission();
  Wire.requestFrom(0x68,6);

  int16_t GyroX = Wire.read()<<8 | Wire.read();
  int16_t GyroY = Wire.read()<<8 | Wire.read();
  int16_t GyroZ = Wire.read()<<8 | Wire.read();

  RateRoll = GyroX / 65.5 - RateCalibrationRoll;
  RatePitch = GyroY / 65.5 - RateCalibrationPitch;
  RateYaw = GyroZ / 65.5 - RateCalibrationYaw;

  AccX = AccXLSB / 4096.0 - AccXCalibration;
  AccY = AccYLSB / 4096.0 - AccYCalibration;
  AccZ = AccZLSB / 4096.0 - AccZCalibration;

  AngleRoll = atan(AccY / sqrt(AccX*AccX + AccZ*AccZ)) * 57.29;
  AnglePitch = -atan(AccX / sqrt(AccY*AccY + AccZ*AccZ)) * 57.29;
}

// ================= KALMAN =================
void kalmanUpdate() {
  KalmanAngleRoll += t * RateRoll;
  KalmanUncertaintyRoll += t*t*16;
  float K = KalmanUncertaintyRoll / (KalmanUncertaintyRoll + 9);
  KalmanAngleRoll += K * (AngleRoll - KalmanAngleRoll);
  KalmanUncertaintyRoll *= (1 - K);

  KalmanAnglePitch += t * RatePitch;
  KalmanUncertaintyPitch += t*t*16;
  K = KalmanUncertaintyPitch / (KalmanUncertaintyPitch + 9);
  KalmanAnglePitch += K * (AnglePitch - KalmanAnglePitch);
  KalmanUncertaintyPitch *= (1 - K);

  KalmanAngleRoll = constrain(KalmanAngleRoll, -20, 20);
  KalmanAnglePitch = constrain(KalmanAnglePitch, -20, 20);
}

// ================= PID FUNCTION =================
float pid(float error, float P, float I, float D, float &prevError, float &prevI) {
  float Pterm = P * error;
  float Iterm = prevI + I * (error + prevError) * (t/2);
  Iterm = constrain(Iterm, -400, 400);
  float Dterm = D * (error - prevError) / t;

  float output = Pterm + Iterm + Dterm;
  output = constrain(output, -400, 400);

  prevError = error;
  prevI = Iterm;

  return output;
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);

  Wire.begin();
  Wire.setClock(400000);

  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  mot1.attach(25,1000,2000);
  mot2.attach(18,1000,2000);
  mot3.attach(19,1000,2000);
  mot4.attach(26,1000,2000);

  mot1.write(0);
  mot2.write(0);
  mot3.write(0);
  mot4.write(0);

  LoopTimer = micros();
}

// ================= LOOP =================
void loop() {

  readIMU();
  kalmanUpdate();

  // Receiver mapping
  DesiredRateRoll  = 0.1 * (ReceiverValue[0] - 1500);
  DesiredRatePitch = 0.1 * (ReceiverValue[1] - 1500);
  DesiredRateYaw   = 0.15 * (ReceiverValue[3] - 1500);
  InputThrottle    = ReceiverValue[2];

  // Angle PID → Rate
  float targetRoll  = pid(DesiredRateRoll - KalmanAngleRoll, PAngleRoll, IAngleRoll, DAngleRoll, PrevErrorRoll, PrevIRoll);
  float targetPitch = pid(DesiredRatePitch - KalmanAnglePitch, PAnglePitch, IAnglePitch, DAnglePitch, PrevErrorPitch, PrevIPitch);

  // Rate PID
  InputRoll  = pid(targetRoll - RateRoll, PRateRoll, IRateRoll, DRateRoll, PrevErrorRoll, PrevIRoll);
  InputPitch = pid(targetPitch - RatePitch, PRatePitch, IRatePitch, DRatePitch, PrevErrorPitch, PrevIPitch);
  InputYaw   = pid(DesiredRateYaw - RateYaw, PRateYaw, IRateYaw, DRateYaw, PrevErrorYaw, PrevIYaw);

  // Motor mixing
  float m1 = InputThrottle - InputRoll - InputPitch - InputYaw;
  float m2 = InputThrottle - InputRoll + InputPitch + InputYaw;
  float m3 = InputThrottle + InputRoll + InputPitch - InputYaw;
  float m4 = InputThrottle + InputRoll - InputPitch + InputYaw;

  m1 = constrain(m1, ThrottleIdle, 2000);
  m2 = constrain(m2, ThrottleIdle, 2000);
  m3 = constrain(m3, ThrottleIdle, 2000);
  m4 = constrain(m4, ThrottleIdle, 2000);

  if (InputThrottle < 1030) {
    m1 = m2 = m3 = m4 = ThrottleCutOff;
  }

  mot1.write(m1 * 0.18 - 180);
  mot2.write(m2 * 0.18 - 180);
  mot3.write(m3 * 0.18 - 180);
  mot4.write(m4 * 0.18 - 180);

  // Loop timing
  while (micros() - LoopTimer < (t * 1000000));
  LoopTimer = micros();
}