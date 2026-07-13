
#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

typedef struct {
    // controller gains
    float Kp;
    float Ki;

    // output limits
    float limMin;
    float limMax;

    // sample time in seconds
    float T;

    // Controller memory
    float integrator;
    float prevError;

    // Controller output
    float out;

} PIDController;

void PIDController_Init(PIDController* pid);
float PIDController_Update(PIDController* pid, float setpoint, float measurement);

#endif  // PID_CONTROLLER_H