#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <MPU6050.h>
MPU6050 mpu;
const char* ssid = "No Internet";
const char* password = "password";
WiFiUDP udp;
const char* udpAddress = "10.243.41.71";
const int udpPort = 4320;
float roll = 0, pitch = 0;
float alpha = 0.96;
float roll_offset = 0, pitch_offset = 0;
int16_t ax, ay, az, gx, gy, gz;
unsigned long lastTime = 0;
float dt;
void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu.initialize();
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
      delay(200);
  }
  udp.begin(udpPort);
  if(!mpu.testConnection()) {
      Serial.println("MPU6050 Connection Failed!");
      while(1);
  }
  Serial.println("Calibrating... Keep drone flat and still");
  delay(1000);
  float tempRoll = 0, tempPitch = 0;
  int samples = 200;
  for(int i = 0; i < samples; i++) {
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    float accRoll = atan2(ay, az) * 57.2958;
    float accPitch = atan2(-ax, sqrt(ay*ay + az*az)) * 57.2958;
    tempRoll += accRoll;
    tempPitch += accPitch;
    delay(10);
  }
  roll_offset = tempRoll / samples;
  pitch_offset = tempPitch / samples;
  Serial.println("Calibration Done");
  Serial.print("Roll Offset: "); Serial.println(roll_offset);
  Serial.print("Pitch Offset: "); Serial.println(pitch_offset);
  lastTime = millis();
}

void loop() {
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  unsigned long currentTime = millis();
  dt = (currentTime - lastTime) / 1000.0;
  lastTime = currentTime;
  float gyroRollRate = gx / 131.0;
  float gyroPitchRate = gy / 131.0;
  float accRoll = atan2(ay, az) * 57.2958;
  float accPitch = atan2(-ax, sqrt(ay*ay + az*az)) * 57.2958;
  roll = alpha * (roll + gyroRollRate * dt) + (1 - alpha) * accRoll;
  pitch = alpha * (pitch + gyroPitchRate * dt) + (1 - alpha) * accPitch;
  float roll_corrected = roll - roll_offset;
  float pitch_corrected = pitch - pitch_offset;
  char buffer[50];
  snprintf(buffer, sizeof(buffer), "%.2f,%.2f", roll_corrected, pitch_corrected);
  udp.beginPacket(udpAddress, udpPort);
  udp.print(buffer);
  udp.endPacket();
  Serial.print("Roll: ");
  Serial.print(roll_corrected);
  Serial.print(" | Pitch: ");
  Serial.println(pitch_corrected);
  delay(10);
}