#include <Wire.h>
#include <Adafruit_BMP280.h>
#include "baro.h"
#include "config.h"

Adafruit_BMP280 bmp;

void init_baro() {
    if (!bmp.begin(0x76)) {
        Serial.println("BMP280 connection failed");
        while (1);
    }
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_500);
}

float read_baro() {
    float pressure = bmp.readPressure()/ 100.0;
    float altitude = bmp.readAltitude(1013.25);
    return altitude;
}