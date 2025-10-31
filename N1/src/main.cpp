#include <Arduino.h>
#include <Wire.h>
#include <HardwareSerial.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "crsf.h"  // Full CRSF parser from GitHub

// CRSF config
#define CRSF_BAUDRATE 420000
HardwareSerial SerialCRSF(2);
CRSF crsf;  // CRSF parser instance
int16_t channels[16] = {0};  // RC channels (0:throttle, 1:roll, 2:pitch, 3:yaw)

// MPU6050
Adafruit_MPU6050 mpu;
sensors_event_t a, g, temp;

// Motor PWM pins (adjust if Efreescover remaps)
const int motorPins[4] = {12, 13, 14, 15};  // GPIO12-15
const int freq = 50;  // Hz for ESC
const int resolution = 16;  // Bits
int motorPWMs[4] = {1000, 1000, 1000, 1000};  // µs (1000=off, 2000=full)

// Mixing gains
float rollGain = 200.0;
float pitchGain = 200.0;
float yawGain = 150.0;

// State
bool armed = false;
unsigned long lastUpdate = 0;
const unsigned long loopInterval = 10;  // 100Hz

// ESC calibration
void calibrateESCs() {
  Serial.println("Calibrating ESCs: Full throttle then min...");
  for (int i = 0; i < 4; i++) {
    ledcWrite(i, map(2000, 1000, 2000, 3277, 6553));
  }
  delay(2000);
  for (int i = 0; i < 4; i++) {
    ledcWrite(i, map(1000, 1000, 2000, 3277, 6553));
  }
  delay(1000);
  Serial.println("ESC calibration done.");
}

// Arm/disarm check
void checkArm() {
  int throttle = channels[0];
  int yaw = channels[3];
  if (!armed && throttle < 1050 && yaw > 1800) {
    armed = true;
    Serial.println("Armed!");
  } else if (armed && throttle < 1050 && yaw < 1200) {
    armed = false;
    for (int i = 0; i < 4; i++) motorPWMs[i] = 1000;
    Serial.println("Disarmed!");
  }
}

// Basic mixing
void mixMotors() {
  if (!armed) {
    for (int i = 0; i < 4; i++) motorPWMs[i] = 1000;
    return;
  }
  int throttle = channels[0];
  int roll = channels[1] - 1500;
  int pitch = channels[2] - 1500;
  int yaw = channels[3] - 1500;

  motorPWMs[0] = throttle + roll + pitch - yaw;  // Front-left
  motorPWMs[1] = throttle - roll + pitch + yaw;  // Front-right
  motorPWMs[2] = throttle + roll - pitch + yaw;  // Rear-left
  motorPWMs[3] = throttle - roll - pitch - yaw;  // Rear-right

  for (int i = 0; i < 4; i++) {
    motorPWMs[i] = constrain(motorPWMs[i], 1000, 2000);
  }
}

// Output PWMs
void updateMotors() {
  for (int i = 0; i < 4; i++) {
    int duty = map(motorPWMs[i], 1000, 2000, 3277, 6553);
    ledcWrite(i, duty);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);  // Ensure Serial stabilizes
  Serial.println("Starting setup...");

  // Init I2C
  Wire.begin(21, 22);  // SDA=21, SCL=22 (verify on Efreescover)

  // Init MPU6050
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050!");
  } else {
    Serial.println("MPU6050 Found!");
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }

  // Init CRSF
  SerialCRSF.begin(CRSF_BAUDRATE, SERIAL_8N1, 4, -1);  // RX=GPIO4
  crsf.begin(&SerialCRSF);  // Initialize CRSF parser
  Serial.println("CRSF initialized.");

  // Init PWM
  for (int i = 0; i < 4; i++) {
    ledcSetup(i, freq, resolution);
    ledcAttachPin(motorPins[i], i);
  }

  calibrateESCs();
  Serial.println("Setup complete. Bind ELRS RX and arm with low throttle + right yaw.");
}

void loop() {
  unsigned long now = millis();
  if (now - lastUpdate < loopInterval) return;
  lastUpdate = now;

  // Update CRSF (full parser)
  if (crsf.update()) {
    for (int i = 0; i < 16; i++) {
      channels[i] = crsf.getChannel(i + 1);  // Channels 1-16
    }
  }

  checkArm();
  mpu.getEvent(&a, &g, &temp);
  float gyroX = g.gyro.x * 180 / PI;
  float gyroY = g.gyro.y * 180 / PI;
  float gyroZ = g.gyro.z * 180 / PI;
  float accX = a.acceleration.x;
  float accY = a.acceleration.y;
  float accZ = a.acceleration.z;
  float pitchAcc = atan2(accY, sqrt(accX * accX + accZ * accZ)) * 180 / PI;
  float rollAcc = atan2(-accX, sqrt(accY * accY + accZ * accZ)) * 180 / PI;

  mixMotors();
  updateMotors();

  // Debug print
  static int printCtr = 0;
  if (++printCtr % 10 == 0) {
    Serial.printf("Thr:%d Roll:%d Pitch:%d Yaw:%d | Gyro(R,P,Y):%.1f %.1f %.1f | AccAng(R,P):%.1f %.1f | Armed:%s\n",
                  channels[0], channels[1], channels[2], channels[3],
                  gyroX, gyroY, gyroZ, rollAcc, pitchAcc, armed ? "YES" : "NO");
  }
}