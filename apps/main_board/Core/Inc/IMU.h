#ifndef IMU_SENSOR_H
#define IMU_SENSOR_H

#include <stdio.h>
#include <math.h>
//#include "TaskManager.h"
#include "usart.h"
#include "main.h"
#include "spi.h"

#define ICM42688_WHO_AM_I      0x75
#define ICM42688_PWR_MGMT0     0x4E
#define ICM42688_GYRO_CONFIG0  0x4F
#define ICM42688_ACCEL_CONFIG0 0x50
#define ICM42688_GYRO_CONFIG1  0x51
#define ICM42688_ACCEL_CONFIG1 0x53
#define ICM42688_ACCEL_DATA_X1 0x1F

#define SPI_READ_BIT           0x80
#define SPI_WRITE_BIT          0x00

/* Moving Average Configuration */
#define MA_WINDOW              10

// SPI_HandleTypeDef hspi4;
// UART_HandleTypeDef huart8;

class IMU {
 public:
  uint32_t tStart = 0;

  void Init();
  void SetGPIO();
  void ResetGPIO();

  uint8_t ReadReg(SPI_HandleTypeDef *hspi, uint8_t reg);
  void WriteReg(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t data);
  void ReadSensors(SPI_HandleTypeDef *hspi, int16_t *a, int16_t *g);
  void Calibrate_Gyro(void);
  float ReadAll();

  // pre kalman getters
  float GetRoll() const { return rollComp; }
  float GetPitch() const { return pitchComp; }
  float GetYaw() const { return yawComp; }

  int16_t accel[3];
  int16_t gyro[3];
  float gyroXOffset = 0.0f;
  float gyroYOffset = 0.0f;
  float gyroZOffset = 0.0f;

private:
  volatile uint8_t imu_whoami = 0;

  /* Moving Average Buffers */
  float ax_hist[MA_WINDOW] = {0}, ay_hist[MA_WINDOW] = {0}, az_hist[MA_WINDOW] = {0};
  float gx_hist[MA_WINDOW] = {0}, gy_hist[MA_WINDOW] = {0}, gz_hist[MA_WINDOW] = {0};
  int ma_idx = 0;

  /* Angle Tracking Variables */
  float pitchComp = 0.0f;
  float rollComp  = 0.0f;
  float yawComp   = 0.0f;
};


#endif 