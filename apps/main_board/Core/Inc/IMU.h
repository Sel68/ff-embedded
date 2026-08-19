#ifndef IMU_SENSOR_H
#define IMU_SENSOR_H

#include <math.h>
#include <stdio.h>

#include "main.h"
#include "spi.h"
#include "usart.h"

#define ICM42688_INTF_CONFIG0 0x4C  // [5:4]=endian, [1:0]=UI_SIFS_CFG
#define ICM42688_INT_CONFIG 0x14    // INT1 mode/drive/polarity
#define ICM42688_INT_CONFIG1 0x64   // bit4 INT_ASYNC_RESET (must clear to 0)
#define ICM42688_INT_SOURCE0 0x65   // bit3 UI_DRDY_INT1_EN
#define ICM42688_INT_STATUS 0x2D    // bit3 DATA_RDY_INT (cleared on read)

#define ICM42688_INTF_CONFIG0 0x4C  // [5:4]=endian, [1:0]=UI_SIFS_CFG
#define ICM42688_GYRO_ACCEL_CONFIG0 0x52
#define ICM42688_DEVICE_CONFIG 0x11
#define ICM42688_WHO_AM_I 0x75
#define ICM42688_PWR_MGMT0 0x4E
#define ICM42688_GYRO_CONFIG0 0x4F
#define ICM42688_ACCEL_CONFIG0 0x50
#define ICM42688_GYRO_CONFIG1 0x51
#define ICM42688_ACCEL_CONFIG1 0x53
#define ICM42688_ACCEL_DATA_X1 0x1F

#define SPI_READ_BIT 0x80
#define SPI_WRITE_BIT 0x00

class IMU {
 public:
  uint32_t tStart = 0;

  bool Init();
  void SetGPIO();
  void ResetGPIO();

  uint8_t ReadReg(SPI_HandleTypeDef* hspi, uint8_t reg);
  void WriteReg(SPI_HandleTypeDef* hspi, uint8_t reg, uint8_t data);
  void ReadSensors(SPI_HandleTypeDef* hspi, int16_t* a, int16_t* g);
  void Calibrate_Gyro(void);
  float ReadAll();

  bool IsNewDataAvailable();

  inline float GetYaw() const { return yawComp; }

  int16_t accel[3];
  int16_t gyro[3];
  float gyr_radDs[3];
  float acc_mDs2[3];
  float gyroXOffset = 0.0f;
  float gyroYOffset = 0.0f;
  float gyroZOffset = 0.0f;

  __attribute__((section(".spi4_dma"), aligned(32))) static uint8_t txData_reg[16];
  __attribute__((section(".spi4_dma"), aligned(32))) static uint8_t rxData_reg[16];

 private:
  uint8_t imu_whoami = 0;

  float yawComp;
};

#endif