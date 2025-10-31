#ifndef SENSOR_READER_H
#define SENSOR_READER_H

#include <Wire.h>
#include <MPU6050.h>
#include <Adafruit_BMP280.h>

MPU6050 mpu;
Adafruit_BMP280 bmp;

class SensorReader {
private:
  float rollRate, pitchRate, yawRate, altitude;
  float altOffset = 0;

public:
  void init() {
    Wire.begin();
    mpu.initialize();
    if (!mpu.testConnection()) Serial.println("MPU6050 failed");
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);
    if (!bmp.begin(0x76)) Serial.println("BMP280 failed");  // Default I2C address
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, 
                    Adafruit_BMP280::SAMPLING_X2, 
                    Adafruit_BMP280::SAMPLING_X16, 
                    Adafruit_BMP280::FILTER_X16, 
                    Adafruit_BMP280::STANDBY_MS_500);
    delay(100);
    altitude = bmp.readAltitude(1013.25);  // Calibrate with sea-level pressure
    altOffset = altitude;  // Zero at startup
  }

  void update() {
    int16_t gx, gy, gz;
    mpu.getRotation(&gx, &gy, &gz);
    rollRate = gx / 131.0;   // Calibrate offsets in practice
    pitchRate = gy / 131.0;
    yawRate = gz / 131.0;
    altitude = bmp.readAltitude(1013.25) - altOffset;
  }

  float getRollRate() { return rollRate; }
  float getPitchRate() { return pitchRate; }
  float getYawRate() { return yawRate; }
  float getAltitude() { return altitude; }
};

#endif