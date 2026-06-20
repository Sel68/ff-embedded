#ifndef MAG_SENSOR_H
#define MAG_SENSOR_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "TaskManager.h"
#include "main.h"
#include "spi.h"
#include "usart.h"
#include <cmath>

#define LIS3MDL_WHO_AM_I_REG 0x0F
#define LIS3MDL_CTRL_REG1 0x20
#define LIS3MDL_CTRL_REG2 0x21
#define LIS3MDL_CTRL_REG3 0x22
#define LIS3MDL_CTRL_REG4 0x23
#define LIS3MDL_CTRL_REG5 0x24
#define LIS3_STATUS_REG 0x27
#define LIS3MDL_OUT_X_L 0x28
#define LIS3_LSB_PER_GAUSS 6842.0f
#define LIS3MDL_WHOAMI_VALUE 0x3D
#define CAL_MAX 1500


#define MAG_CALIBRATE_MODE  0

#define MAG_OFFSET_X  -29.4797f
#define MAG_OFFSET_Y  35.8156f
#define MAG_OFFSET_Z  -7.3736f
#define MAG_SCALE_X   0.9863f
#define MAG_SCALE_Y   1.0061f
#define MAG_SCALE_Z   1.0080f


typedef struct {
  float x;
  float y;
  float z;
} Mag_t; 

class MAG {
 public:
  uint8_t WhoAmI();

  void Init(void);
  void Calibrate(uint32_t duration_ms);
  void ReadMag();
  float GetHeading();

  Mag_t data;

  float mag_offset[3] = {0.0f, 0.0f, 0.0f};
  float mag_scale[3] = {1.0f, 1.0f, 1.0f};
 private:
  void ReadMulti(uint8_t reg, uint8_t* data, uint8_t len);
  void SetGPIO();
  void ResetGPIO();
  void WriteReg(uint8_t reg, uint8_t val);
  uint8_t ReadReg(uint8_t reg);
  bool NewData(uint8_t* rx);
};

#endif /* LIS3MDL_H */

/*
Calibration.
Magnetometer calibration is DEFERRED until the board is mounted in the
robot: nearby motors, magnets and ferrous metal distort the field
(hard-iron offset + soft-iron scaling), so calibrating on the bench would
not reflect the in-robot environment. The correction below is therefore a
no-op (offset 0, scale 1) until real values are supplied.*
Storage per axis (x, y, z):
offset[3] - hard-iron bias in microtesla, subtracted from each reading.
scale[3]  - soft-iron scale factor, multiplied after the offset.*
lis3_read() applies: mag_uT[i] = (mag_uT[i] - offset[i]) * scale[i].*
Call lis3_set_calibration() with values from an in-robot calibration
routine (to be written later) to enable the correction.*/