#include <Wire.h> 
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "imu.h"
#include "config.h"

Adafruit_MPU6050 mpu;

void init_imu() {
  if (!mpu.begin()) {
    Serial.println("MPU6050 connection failed");
    while (1);
  }
  mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
}

void read_imu(float* r, float* p, float* y) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  float gx_rad = g.gyro.x;
  float gy_rad = g.gyro.y;
  float gz_rad = g.gyro.z;

  static float roll_f = 0, pitch_f = 0, yaw_f = 0;
  roll_f = 0.98 * (roll_f + gx_rad * DT) + 0.02 * atan2(a.acceleration.y, a.acceleration.z) * 180 / M_PI;
  pitch_f = 0.98 * (pitch_f + gy_rad * DT) + 0.02 * atan2(-a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180 / M_PI;
  yaw_f += gz_rad * DT * 180 / M_PI;

  *r = roll_f;
  *p = pitch_f;
  *y = yaw_f;
}