#include <WiFi.h>
#include "esp_camera.h"
#include <Wire.h>
#include "CRSFParser.h"
#include "SensorReader.h"
#include "PIDController.h"
#include "Mixer.h"
#include "AltitudeController.h"

// CRSF UART pins
#define RXD2 4
#define TXD2 2

// PWM pins for motors
#define MOTOR1_PIN 12  // Front-left
#define MOTOR2_PIN 13  // Front-right
#define MOTOR3_PIN 0   // Rear-left
#define MOTOR4_PIN 1   // Rear-right

// Camera config
#define PWDN_GPIO_NUM    32
#define RESET_GPIO_NUM   -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM    26
#define SIOC_GPIO_NUM    27
#define Y9_GPIO_NUM      35
#define Y8_GPIO_NUM      34
#define Y7_GPIO_NUM      39
#define Y6_GPIO_NUM      36
#define Y5_GPIO_NUM      21
#define Y4_GPIO_NUM      19
#define Y3_GPIO_NUM      18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM   25
#define HREF_GPIO_NUM    23
#define PCLK_GPIO_NUM    22

// Globals
HardwareSerial SerialCRSF(2);
CRSFParser crsf;
SensorReader imu;
PIDController pidRoll, pidPitch, pidYaw;
AltitudeController altCtrl;
Mixer mixer;

// WiFi for camera
const char* ssid = "DroneCam";
const char* password = "12345678";

void setup() {
  Serial.begin(115200);
  SerialCRSF.begin(420000, SERIAL_8N1, RXD2, TXD2);

  // Init camera
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;
  config.jpeg_quality = 12;
  config.fb_count = 1;
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x", err);
    return;
  }

  // WiFi AP
  WiFi.softAP(ssid, password);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  // Init modules
  Wire.begin(14, 2);  // SDA=14, SCL=2
  imu.init();
  crsf.init(&SerialCRSF);
  pidRoll.init(3.5, 0.1, 0.3);  // Tighter for iNav-like stability
  pidPitch.init(3.5, 0.1, 0.3);
  pidYaw.init(4.5, 0.15, 0.4);
  altCtrl.init(2.0, 0.05, 0.1);  // Altitude PID
  mixer.init(MOTOR1_PIN, MOTOR2_PIN, MOTOR3_PIN, MOTOR4_PIN);

  // PWM setup (50Hz for ESCs)
  ledcSetup(0, 50, 16); ledcAttachPin(MOTOR1_PIN, 0);
  ledcSetup(1, 50, 16); ledcAttachPin(MOTOR2_PIN, 1);
  ledcSetup(2, 50, 16); ledcAttachPin(MOTOR3_PIN, 2);
  ledcSetup(3, 50, 16); ledcAttachPin(MOTOR4_PIN, 3);

  Serial.println("Drone FC Ready. Arm: Ch5 low. Alt Hold: Ch6 high. Stream: http://" + WiFi.softAPIP().toString() + "/stream");
}

void loop() {
  crsf.update();
  imu.update();

  // Auto PID tuning
  autoTunePIDs();

  float dt = 0.001;  // 1ms loop
  float rollError = crsf.getChannel(1) - 1500;  // RC center 1500us
  float pitchError = crsf.getChannel(2) - 1500;
  float yawError = crsf.getChannel(3) - 1500;
  float throttle = crsf.getChannel(0);  // Raw us
  bool altHold = crsf.getChannel(5) > 1700;  // Ch6 for alt hold

  float rollRate = pidRoll.compute(imu.getRollRate(), rollError / 500.0 * 200.0, dt);
  float pitchRate = pidPitch.compute(imu.getPitchRate(), pitchError / 500.0 * 200.0, dt);
  float yawRate = pidYaw.compute(imu.getYawRate(), yawError / 500.0 * 200.0, dt);

  // Altitude hold
  static float altTarget = 0;
  if (altHold && throttle > 1100) {  // Only lock when armed and throttle non-zero
    if (altCtrl.lastAlt == 0) altTarget = imu.getAltitude();  // Lock on enable
    float throttleAdj = altCtrl.compute(altTarget, imu.getAltitude(), dt);
    throttle = throttleAdj;
  } else {
    altCtrl.lastAlt = 0;  // Reset for next lock
  }

  bool armed = crsf.getChannel(4) < 1100;
  int16_t outputs[4];
  mixer.mix(throttle, rollRate, pitchRate, yawRate, armed, outputs);

  ledcWrite(0, map(outputs[0], 1000, 2000, 0, 65535));
  ledcWrite(1, map(outputs[1], 1000, 2000, 0, 65535));
  ledcWrite(2, map(outputs[2], 1000, 2000, 0, 65535));
  ledcWrite(3, map(outputs[3], 1000, 2000, 0, 65535));

  delay(1);
}

// Auto PID tuning: Gyro variance + altitude stability
void autoTunePIDs() {
  static float gyroVar = 0, altVar = 0;
  static unsigned long lastTune = 0;
  static float lastAlt = 0;
  if (millis() - lastTune > 1000) {
    gyroVar = (imu.getRollRate() * imu.getRollRate() + imu.getPitchRate() * imu.getPitchRate()) / 2;
    float currAlt = imu.getAltitude();
    altVar = abs(currAlt - lastAlt);
    lastAlt = currAlt;
    if (gyroVar > 50) {  // Oscillating
      pidRoll.kp -= 0.1; pidPitch.kp -= 0.1;
    } else if (gyroVar < 10) {  // Sluggish
      pidRoll.kp += 0.05; pidPitch.kp += 0.05;
    }
    if (altVar > 0.5) {  // Altitude drift
      altCtrl.kp -= 0.05;
    } else if (altVar < 0.1) {
      altCtrl.kp += 0.02;
    }
    pidRoll.kp = constrain(pidRoll.kp, 1.0, 10.0);
    pidPitch.kp = constrain(pidPitch.kp, 1.0, 10.0);
    altCtrl.kp = constrain(altCtrl.kp, 1.0, 5.0);
    lastTune = millis();
  }
}