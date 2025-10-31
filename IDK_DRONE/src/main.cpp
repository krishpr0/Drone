#include <Arduino.h>
#include <Wire.h>
#include "crsf.h"
#include "imu.h"
#include "baro.h"
#include "gps.h"
#include "pid.h"
#include "mixer.h"
#include "flight_modes.h"
#include "config.h"

float roll, pitch, yaw;      // IMU angles (deg)
float alt_hold_setpoint = 0; // m
float pos_hold_setpoint[2] = {0, 0}; // lat/lon offset
uint8_t flight_mode = 1;     // Default to angle mode
bool armed = false;

void setup() {
  Serial.begin(115200);
  Wire.begin(IMU_SDA, IMU_SCL); // ESP32 I2C: SDA=GPIO21, SCL=GPIO22
  init_crsf();
  init_imu();
  init_baro();
  init_gps();
  init_pids();
  init_mixer();
  init_escs();
  arm(false);
  Serial.println("ESP32 Drone FC Ready - Angle Mode, CRSF Input, BMP280");
}

void loop() {
  uint32_t now = micros();
  static uint32_t last_loop = 0;
  if ((now - last_loop) < (1000000 / LOOP_FREQ)) return;
  last_loop = now;

  // Read sensors
  read_imu(&roll, &pitch, &yaw);
  float altitude = read_baro();
  float lat, lon; read_gps(&lat, &lon);

  // Read RC (CRSF)
  uint16_t channels[8];
  read_crsf(channels);
  armed = (channels[4] > ARM_THRESHOLD);
  flight_mode = (channels[5] > 1500) ? 2 : (channels[5] > 1700) ? 3 : 1;  // AUX2: alt-hold if mid, pos-hold if high

  if (!armed) {
    arm(false);
    set_all_escs(THROT_MIN);
    return;
  }

  // Flight logic
  float rc_roll = map_rc(channels[0]);
  float rc_pitch = map_rc(channels[1]);
  float rc_yaw = map_rc(channels[3]);
  float rc_throt = map_rc(channels[2]);

  switch (flight_mode) {
    case 1: // Angle
      update_angle(rc_roll, rc_pitch, rc_yaw, rc_throt, roll, pitch, yaw);
      break;
    case 2: // Alt-hold
      alt_hold_setpoint = altitude;
      update_alt_hold(rc_roll, rc_pitch, rc_yaw, rc_throt, roll, pitch, yaw, altitude);
      break;
    case 3: // Pos-hold
      if (gps_fix()) {
        pos_hold_setpoint[0] = lat;
        pos_hold_setpoint[1] = lon;
        update_pos_hold(rc_roll, rc_pitch, rc_yaw, rc_throt, roll, pitch, yaw, altitude, lat, lon);
      } else {
        update_angle(rc_roll, rc_pitch, rc_yaw, rc_throt, roll, pitch, yaw);
      }
      break;
  }

  // Mix and output
  float motors[4];
  mix_motors(roll_cmd, pitch_cmd, yaw_cmd, throt_cmd, motors);
  set_escs(motors);

  // Log
  Serial.printf("Mode:%d Armed:%d Alt:%.2f Roll:%.1f Ch1:%d\n", flight_mode, armed, altitude, roll, channels[0]);
}