#ifndef ALTITUDE_CONTROLLER_H
#define ALTITUDE_CONTROLLER_H

class AltitudeController {
public:
  float kp, ki, kd;
  float integral, prevError, maxIntegral = 200.0;
  float lastAlt = 0;

  void init(float p, float i, float d) {
    kp = p; ki = i; kd = d;
    integral = prevError = 0;
  }

  float compute(float setpoint, float measurement, float dt) {
    float error = setpoint - measurement;
    integral += error * dt;
    integral = constrain(integral, -maxIntegral, maxIntegral);
    float derivative = (error - prevError) / dt;
    prevError = error;
    float output = kp * error + ki * integral + kd * derivative;
    return constrain(1000 + output * 1000, 1000, 2000);  // PWM us
  }
};

#endif