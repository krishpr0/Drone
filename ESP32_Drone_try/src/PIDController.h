#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PIDController {
public:
  float kp, ki, kd;
  float integral, prevError, maxIntegral = 100.0;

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
    return kp * error + ki * integral + kd * derivative;
  }
};

#endif