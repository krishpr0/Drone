#ifndef CONFIG_H
#define CONFIG_H

// Hardware pins
#define IMU_SDA 14  // ESP32-CAM I2C SDA
#define IMU_SCL 15  // ESP32-CAM I2C SCL
#define ESC_PIN_M1 0
#define ESC_PIN_M2 1
#define ESC_PIN_M3 3
#define ESC_PIN_M4 13

// Flight parameters
#define LOOP_FREQ 400  // Hz
#define THROT_MIN 1000 // us
#define THROT_MAX 2000 // us
#define ANGLE_MAX 25   // deg
#define YAW_RATE_MAX 200 // deg/s
#define ARM_THRESHOLD 1700 // us

// PID parameters
#define KP_ROLL 1.0
#define KI_ROLL 0.1
#define KD_ROLL 0.05
#define KP_PITCH 1.0
#define KI_PITCH 0.1
#define KD_PITCH 0.05
#define KP_YAW 1.0
#define KI_YAW 0.0
#define KD_YAW 0.0
#define KP_ALT 0.5
#define KI_ALT 0.05
#define KD_ALT 0.02
#define KP_POS 0.1
#define KI_POS 0.01
#define KD_POS 0.0
#define PID_OUT_MAX 400

// Timing
#define DT (1.0 / LOOP_FREQ)

#endif