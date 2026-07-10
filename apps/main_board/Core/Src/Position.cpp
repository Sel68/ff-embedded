#include "Position.h"
#include <math.h>
#include <stdio.h>

float Position::NormalizeAngle(float a) {
    while (a >  180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}

float Position::NormalizeHeading(float h) {
    while (h <   0.0f) h += 360.0f;
    while (h >= 360.0f) h -= 360.0f;
    return h;
}

void Position::KalmanUpdate(KalmanState& k, float measured, float rate,
                          float dt, float R)
{
    // 1. Project state ahead using gyro rate
    k.angle += dt * (rate - k.bias);
    k.angle  = NormalizeAngle(k.angle);

    // 2. Project error covariance ahead
    k.P[0][0] += dt * (dt * k.P[1][1] - k.P[0][1] - k.P[1][0] + Q_angle);
    k.P[0][1] -= dt * k.P[1][1];
    k.P[1][0] -= dt * k.P[1][1];
    k.P[1][1] += Q_bias * dt;

    // 3. Kalman gain
    float S    = k.P[0][0] + R;
    float K[2] = { k.P[0][0] / S, k.P[1][0] / S };

    // 4. Innovation — wrap to ±180 so we never jump across ±180 boundary
    float y = NormalizeAngle(measured - k.angle);

    // 5. Update state
    k.angle = NormalizeAngle(k.angle + K[0] * y);
    k.bias  += K[1] * y;

    // 6. Update covariance
    float P00 = k.P[0][0], P01 = k.P[0][1];
    k.P[0][0] -= K[0] * P00;
    k.P[0][1] -= K[0] * P01;
    k.P[1][0] -= K[1] * P00;
    k.P[1][1] -= K[1] * P01;
}

void Position::Init() {
    last_tick_ = HAL_GetTick();

    // Seed roll/pitch from first accel reading so Kalman starts near truth
    // rather than always from 0
    // imu_.ReadSensors(&hspi4, imu_.accel, imu_.gyro);

    float ax = (float)imu_.accel[0] / 16384.0f;
    float ay = (float)imu_.accel[1] / 16384.0f;
    float az = (float)imu_.accel[2] / 16384.0f;

    float init_pitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.29578f;
    float init_roll  = atan2f( ay, az)                   * 57.29578f;

    kf_roll_.angle  = init_roll;
    kf_pitch_.angle = init_pitch;
    // yaw starts at 0 — magnetometer will pull it to truth on first update

    UART_PRINTF("[Position] Init: pitch=%.1f roll=%.1f\r\n", init_pitch, init_roll);
}

void Position::Update()
{
    // ── dt ───────────────────────────────────────────────────────────────
    uint32_t now = HAL_GetTick();
    float dt = (float)(now - last_tick_) / 1000.0f;
    last_tick_ = now;
    if (dt <= 0.0f || dt > 0.5f) dt = 0.01f;  // guard against stale tick

    // ── 1. Read IMU ──────────────────────────────────────────────────────
    // imu_.ReadSensors(&hspi4, imu_.accel, imu_.gyro);

    float ax = (float)imu_.accel[0] / 16384.0f;  // g
    float ay = (float)imu_.accel[1] / 16384.0f;
    float az = (float)imu_.accel[2] / 16384.0f;

    float gx = ((float)imu_.gyro[0] / 16.4f) - imu_.gyroXOffset;  // dps
    float gy = ((float)imu_.gyro[1] / 16.4f) - imu_.gyroYOffset;
    float gz = ((float)imu_.gyro[2] / 16.4f) - imu_.gyroZOffset;

    // ── 2. Reject accel spikes (SPI glitch or hard vibration) ───────────
    float accel_mag = sqrtf(ax*ax + ay*ay + az*az);
    if (accel_mag < 0.5f || accel_mag > 2.0f) {
        // Don't update this frame — gyro will coast
        return;
    }

    // ── 3. Accel-derived roll and pitch (measurement for Kalman) ─────────
    //   Standard aerospace convention:
    //   Pitch = rotation around Y (nose up/down)  → driven by gy
    //   Roll  = rotation around X (wing tilt)     → driven by gx
    float accel_pitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.29578f;
    float accel_roll  = atan2f( ay, az)                   * 57.29578f;

    // ── 4. Kalman: roll and pitch ────────────────────────────────────────
    KalmanUpdate(kf_pitch_, accel_pitch, gy, dt, R_accel);
    KalmanUpdate(kf_roll_,  accel_roll,  gx, dt, R_accel);

    pitch_ = kf_pitch_.angle;
    roll_  = kf_roll_.angle;

    // ── 5. Read magnetometer (already corrected inside ReadMag) ──────────
    mag_.ReadMag();

    float mx = mag_.data.x;
    float my = mag_.data.y;
    float mz = mag_.data.z;

    // ── 6. Tilt compensation using Kalman-filtered pitch and roll ─────────
    //   Projects the 3-D mag vector onto the horizontal plane
    float pitch_r = pitch_ * 0.01745329f;  // deg → rad
    float roll_r  = roll_  * 0.01745329f;

    float cos_p = cosf(pitch_r), sin_p = sinf(pitch_r);
    float cos_r = cosf(roll_r),  sin_r = sinf(roll_r);

    float mx_h = mx * cos_p
               + my * sin_r * sin_p
               + mz * cos_r * sin_p;

    float my_h = my * cos_r
               - mz * sin_r;

    // ── 7. Mag-derived heading (measurement for yaw Kalman) ──────────────
    float mag_yaw = atan2f(-my_h, mx_h) * 57.29578f;
    mag_yaw = NormalizeAngle(mag_yaw);  // keep ±180 for Kalman innovation

    // ── 8. Kalman: yaw — gyro Z drives prediction, mag corrects drift ────
    KalmanUpdate(kf_yaw_, mag_yaw, gz, dt, R_mag);
    yaw_ = NormalizeHeading(kf_yaw_.angle);  // output as 0–360°

    // ── 9. Print ─────────────────────────────────────────────────────────
    UART_PRINTF("Roll:%.2f,Pitch:%.2f,Yaw:%.2f\r\n", roll_, pitch_, yaw_);
}