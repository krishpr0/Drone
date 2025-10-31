#include <TinyGPS++.h>
#include <Arduino.h>
#include "gps.h"
#include "config.h"

TinyGPSPlus gps;

void init_gps() {
  Serial2.begin(9600, SERIAL_8N1, 2, 4); // RX=GPIO2, TX=GPIO4
}

bool gps_fix() {
  return gps.location.isValid();
}

void read_gps(float* lat, float* lon) {
  while (Serial2.available()) gps.encode(Serial2.read());
  *lat = gps.location.lat();
  *lon = gps.location.lng();
}