#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <SPIFFS.h>
#include <Wire.h>
#include <ESP32Servo.h>

// WiFi credentials
const char* ssid = "No Internet";
const char* password = "password";

// PID Gains
float PRateRoll = 0.72; 
float IRateRoll = 0.7;
float DRateRoll = 0.0085;

float PRatePitch = PRateRoll;
float IRatePitch = IRateRoll;
float DRatePitch = DRateRoll;

float PRateYaw = 3;
float IRateYaw = 2;
float DRateYaw = 0;

// Loop timing
uint32_t LoopTimer;
float t = 0.004;

// IMU variables
volatile float RatePitch, RateRoll, RateYaw;
volatile float AccX, AccY, AccZ;
volatile float AngleRoll, AnglePitch;

// Motors
Servo mot1, mot2, mot3, mot4;
const int mot1_pin = 25;
const int mot2_pin = 18;
const int mot3_pin = 19;
const int mot4_pin = 26;

// Receiver input
volatile int ReceiverValue[6];
const int channel_1_pin = 36;
const int channel_2_pin = 39;
const int channel_3_pin = 34;
const int channel_4_pin = 35;
const int channel_5_pin = 32;
const int channel_6_pin = 33;

// PID variables
float PtermRoll, ItermRoll, DtermRoll;
float PtermPitch, ItermPitch, DtermPitch;
float PtermYaw, ItermYaw, DtermYaw;

float InputRoll, InputPitch, InputYaw, InputThrottle;
float DesiredRateRoll, DesiredRatePitch, DesiredRateYaw;

int ThrottleIdle = 1150;
int ThrottleCutOff = 1000;

// Web server
AsyncWebServer server(80);

// ================= SETUP =================
void setup() {
  Serial.begin(115200);

  // SPIFFS
  if(!SPIFFS.begin(true)){
    Serial.println("SPIFFS Error");
    return;
  }

  // WiFi
  WiFi.begin(ssid, password);
  if (WiFi.waitForConnectResult() != WL_CONNECTED) {
    Serial.println("WiFi Failed!");
    return;
  }

  Serial.println(WiFi.localIP());

  // Motors
  mot1.attach(mot1_pin,1000,2000);
  mot2.attach(mot2_pin,1000,2000);
  mot3.attach(mot3_pin,1000,2000);
  mot4.attach(mot4_pin,1000,2000);

  // Stop motors
  mot1.write(0);
  mot2.write(0);
  mot3.write(0);
  mot4.write(0);

  // IMU init
  Wire.begin();
  Wire.setClock(400000);

  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  LoopTimer = micros();
}

// ================= LOOP =================
void loop() {

  // Read IMU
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

  RateRoll = GyroX / 65.5;
  RatePitch = GyroY / 65.5;
  RateYaw = GyroZ / 65.5;

  AccX = AccXLSB / 4096.0;
  AccY = AccYLSB / 4096.0;
  AccZ = AccZLSB / 4096.0;

  AngleRoll = atan(AccY / sqrt(AccX*AccX + AccZ*AccZ)) * 57.29;
  AnglePitch = -atan(AccX / sqrt(AccY*AccY + AccZ*AccZ)) * 57.29;

  // Receiver mapping (simplified)
  DesiredRateRoll = 0.1 * (ReceiverValue[0] - 1500);
  DesiredRatePitch = 0.1 * (ReceiverValue[1] - 1500);
  DesiredRateYaw = 0.15 * (ReceiverValue[3] - 1500);
  InputThrottle = ReceiverValue[2];

  // PID Roll
  float errorRoll = DesiredRateRoll - RateRoll;
  PtermRoll = PRateRoll * errorRoll;
  InputRoll = PtermRoll;

  // PID Pitch
  float errorPitch = DesiredRatePitch - RatePitch;
  PtermPitch = PRatePitch * errorPitch;
  InputPitch = PtermPitch;

  // PID Yaw
  float errorYaw = DesiredRateYaw - RateYaw;
  PtermYaw = PRateYaw * errorYaw;
  InputYaw = PtermYaw;

  // Motor mixing
  float MotorInput1 = InputThrottle - InputRoll - InputPitch - InputYaw;
  float MotorInput2 = InputThrottle - InputRoll + InputPitch + InputYaw;
  float MotorInput3 = InputThrottle + InputRoll + InputPitch - InputYaw;
  float MotorInput4 = InputThrottle + InputRoll - InputPitch + InputYaw;

  // Safety limits
  MotorInput1 = constrain(MotorInput1, ThrottleIdle, 2000);
  MotorInput2 = constrain(MotorInput2, ThrottleIdle, 2000);
  MotorInput3 = constrain(MotorInput3, ThrottleIdle, 2000);
  MotorInput4 = constrain(MotorInput4, ThrottleIdle, 2000);

  if (InputThrottle < 1030) {
    MotorInput1 = MotorInput2 = MotorInput3 = MotorInput4 = ThrottleCutOff;
  }

  // Write to motors
  mot1.write(MotorInput1 * 0.18 - 180);
  mot2.write(MotorInput2 * 0.18 - 180);
  mot3.write(MotorInput3 * 0.18 - 180);
  mot4.write(MotorInput4 * 0.18 - 180);

  // Loop timing
  while (micros() - LoopTimer < (t * 1000000));
  LoopTimer = micros();
}