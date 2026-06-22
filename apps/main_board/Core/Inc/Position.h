#pragma once
#include "IMU.h"
#include "Magnetometer.h"

typedef struct {
    float angle;
    float bias;
    float P[2][2];
} KalmanState;

typedef struct {
    float roll;
    float pitch;
    float yaw;
} Pose_t;

class Position {
public:
    Position(IMU& imu, MAG& mag) : imu_(imu), mag_(mag) {}

    void Init();
    void Update();

    // post kalman update getters
    float GetRoll()  const { return roll_;  }
    float GetPitch() const { return pitch_; }
    float GetYaw()   const { return yaw_;   }

    Pose_t GetPose() const {
        return {roll_, pitch_, yaw_};
    }

private:
    IMU& imu_;
    MAG& mag_;

    KalmanState kf_roll_  = { 0, 0, {{1,0},{0,1}} };
    KalmanState kf_pitch_ = { 0, 0, {{1,0},{0,1}} };
    KalmanState kf_yaw_   = { 0, 0, {{1,0},{0,1}} };

    float roll_  = 0.0f;
    float pitch_ = 0.0f;
    float yaw_   = 0.0f;

    uint32_t last_tick_ = 0;

    // Kalman tuning — adjust if too slow or too twitchy
    const float Q_angle   = 0.001f;
    const float Q_bias    = 0.003f;
    const float R_accel   = 0.03f;   // accel measurement noise
    const float R_mag     = 0.1f;    // mag measurement noise (higher = trust gyro more)

    void   KalmanUpdate(KalmanState& k, float measured, float rate, float dt, float R);
    float  NormalizeAngle(float a);
    float  NormalizeHeading(float h);  // keeps 0–360
};