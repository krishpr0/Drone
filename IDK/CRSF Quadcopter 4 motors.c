/*********************************************************************
 *  CRSF → Quadcopter (4 motors) + existing servos
 *  -------------------------------------------------
 *  • CRSF input on Serial2 (pins 4/2)
 *  • 4 × ESC PWM outputs (50 Hz, 16-bit) → motors 1-4
 *  • Existing 4 × servo PWM outputs (ail, ele, thr, rud) unchanged
 *********************************************************************/

#include <Arduino.h>
#include "crsf.h"

#define RXD2 4
#define TXD2 2

/* ---------- CRSF buffers ---------- */
uint8_t  _rcs_buf[25] {};
uint16_t _raw_rc_values[RC_INPUT_MAX_CHANNELS] {};
uint16_t raw_rc_count{};

/* ---------- Existing servo pins ---------- */
int aileronsPin = 12;
int elevatorPin = 13;
int throttlePin = 14;
int rudderPin   = 15;

int aileronsPWMChannel = 1;
int elevatorPWMChannel = 2;
int throttlePWMChannel = 3;
int rudderPWMChannel   = 4;

/* ---------- NEW: Quad-motor ESC pins & channels ---------- */
int motor1Pin = 5;   // choose any free GPIO
int motor2Pin = 6;
int motor3Pin = 7;
int motor4Pin = 8;

int motor1PWMChannel = 5;
int motor2PWMChannel = 6;
int motor3PWMChannel = 7;
int motor4PWMChannel = 8;

/* ---------- Helper: write 50 Hz 16-bit PWM (1000-2000 µs) ---------- */
void setPWM(int channel, uint16_t us) {
    // 50 Hz → 20 ms period → 65536 counts = 20 ms → 1 µs = 65536/20000 = 3.2768
    uint32_t duty = us * 3.2768f;          // 1000 µs → ~3277, 2000 µs → ~6554
    ledcWrite(channel, duty);
}

/* ---------- Map RC value (1000-2000) → 0-100 % for servos ---------- */
void SetServoPos(float percent, int pwmChannel) {
    uint32_t duty = map(percent, 0, 100, 3276, 6553);   // 1 ms … 2 ms
    ledcWrite(pwmChannel, duty);
}

/* ---------- Map RC throttle (1000-2000) → motor PWM (1000-2000 µs) ---------- */
void setMotor(int channel, uint16_t rcValue) {
    setPWM(channel, rcValue);               // direct µs → ESC
}

/* ================================================================ */
void setup() {
    Serial.begin(460000);
    Serial2.begin(420000, SERIAL_8N1, RXD2, TXD2);

    /* ----- Existing servos ----- */
    ledcSetup(aileronsPWMChannel, 50, 16);
    ledcSetup(elevatorPWMChannel, 50, 16);
    ledcSetup(throttlePWMChannel, 50, 16);
    ledcSetup(rudderPWMChannel,   50, 16);

    ledcAttachPin(aileronsPin, aileronsPWMChannel);
    ledcAttachPin(elevatorPin, elevatorPWMChannel);
    ledcAttachPin(throttlePin, throttlePWMChannel);
    ledcAttachPin(rudderPin,   rudderPWMChannel);

    /* ----- NEW: Quad motors (ESCs) ----- */
    ledcSetup(motor1PWMChannel, 50, 16);
    ledcSetup(motor2PWMChannel, 50, 16);
    ledcSetup(motor3PWMChannel, 50, 16);
    ledcSetup(motor4PWMChannel, 50, 16);

    ledcAttachPin(motor1Pin, motor1PWMChannel);
    ledcAttachPin(motor2Pin, motor2PWMChannel);
    ledcAttachPin(motor3Pin, motor3PWMChannel);
    ledcAttachPin(motor4Pin, motor4PWMChannel);

    /* Arm ESCs (send 1000 µs for a few seconds) */
    setMotor(motor1PWMChannel, 1000);
    setMotor(motor2PWMChannel, 1000);
    setMotor(motor3PWMChannel, 1000);
    setMotor(motor4PWMChannel, 1000);
    delay(3000);
}

/* ================================================================ */
void loop() {
    while (Serial2.available()) {
        size_t numBytesRead = Serial2.readBytes(_rcs_buf, SBUS_BUFFER_SIZE);
        if (numBytesRead > 0) {

            crsf_parse(&_rcs_buf[0], SBUS_BUFFER_SIZE,
                       &_raw_rc_values[0], &raw_rc_count, RC_INPUT_MAX_CHANNELS);

            /* ----- Print first 5 channels (for debugging) ----- */
            Serial.print("Ch1:"); Serial.print(_raw_rc_values[0]);
            Serial.print("\tCh2:"); Serial.print(_raw_rc_values[1]);
            Serial.print("\tCh3:"); Serial.print(_raw_rc_values[2]);
            Serial.print("\tCh4:"); Serial.print(_raw_rc_values[3]);
            Serial.print("\tCh5:"); Serial.print(_raw_rc_values[4]);
            Serial.println();

            /* ----- Map existing servos (0-100 %) ----- */
            int ail  = map(_raw_rc_values[0], 1000, 2000, 0, 100);
            int ele  = map(_raw_rc_values[1], 1000, 2000, 0, 100);
            int thr  = map(_raw_rc_values[2], 1000, 2000, 0, 100);
            int rud  = map(_raw_rc_values[3], 1000, 2000, 0, 100);

            SetServoPos(ail, aileronsPWMChannel);
            SetServoPos(ele, elevatorPWMChannel);
            SetServoPos(thr, throttlePWMChannel);
            SetServoPos(rud, rudderPWMChannel);

            /* ----- NEW: Drive the four quad motors directly from CRSF ----- */
            /*   Assume standard channel order:
                  Ch3 = Throttle (1000-2000 µs)
                  Ch1 = Roll   (ail)
                  Ch2 = Pitch  (ele)
                  Ch4 = Yaw    (rud)
                You can mix them later if you want flight-controller style PID.
                For now we just pass raw throttle to all motors (simple test). */
            uint16_t baseThrottle = _raw_rc_values[2];   // 1000-2000 µs

            /* Simple "pass-through" – all motors get the same throttle.
               Replace the block below with your own mixer when you add a FC. */
            setMotor(motor1PWMChannel, baseThrottle);
            setMotor(motor2PWMChannel, baseThrottle);
            setMotor(motor3PWMChannel, baseThrottle);
            setMotor(motor4PWMChannel, baseThrottle);
        }
    }
}
