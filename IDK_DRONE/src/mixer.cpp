#include <Arduino.h>
#include "mixer.h"
#include "config.h"

void init_mixer() {
  // Empty; ESC init handles PWM setup
}

void init_escs() {
  ledcSetup(0, 50, 16); // Channel 0, 50Hz, 16-bit resolution
  ledcSetup(1, 50, 16); // Channel 1
  ledcSetup(2, 50, 16); // Channel 2
  ledcSetup(3, 50, 16); // Channel 3
  ledcAttachPin(ESC_PIN_M1, 0); // GPIO0
  ledcAttachPin(ESC_PIN_M2, 1); // GPIO1
  ledcAttachPin(ESC_PIN_M3, 2); // GPIO3
  ledcAttachPin(ESC_PIN_M4, 3); // GPIO13
  set_all_escs(THROT_MIN);
}

void mix_motors(float roll, float pitch, float yaw, float throt, float* m) {
  m[0] = throt + pitch + roll - yaw;  // Front-left
  m[1] = throt + pitch - roll + yaw;  // Front-right
  m[2] = throt - pitch + roll + yaw;  // Rear-left
  m[3] = throt - pitch - roll - yaw;  // Rear-right
  for (int i = 0; i < 4; i++) m[i] = constrain(m[i], THROT_MIN, THROT_MAX);
}

void set_escs(float* m) {
  ledcWrite(0, map(m[0], 1000, 2000, 0, 65535)); // Map 1000-2000us to 16-bit PWM
  ledcWrite(1, map(m[1], 1000, 2000, 0, 65535));
  ledcWrite(2, map(m[2], 1000, 2000, 0, 65535));
  ledcWrite(3, map(m[3], 1000, 2000, 0, 65535));
}

void set_all_escs(float val) {
  ledcWrite(0, map(val, 1000, 2000, 0, 65535));
  ledcWrite(1, map(val, 1000, 2000, 0, 65535));
  ledcWrite(2, map(val, 1000, 2000, 0, 65535));
  ledcWrite(3, map(val, 1000, 2000, 0, 65535));
}

void arm(bool state) {
  set_all_escs(state ? THROT_MIN : 0);
}