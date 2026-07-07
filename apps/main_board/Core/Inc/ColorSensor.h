#ifndef COLOR_SENSOR_H
#define COLOR_SENSOR_H

#include <cstdint>

#include "main.h"
#include "i2c.h"
// #include "TaskManager.h"
#include "usart.h"

// TODO: Understand this properly. Might disturb motors I2C thing
#define TCA9548A_ADDR (0x70 << 1)
#define TCS34727_ADDR (0x29 << 1)

#define TCS34727_ENABLE 0x80
#define TCS34727_ATIME 0x81
#define TCS34727_CONTROL 0x8F
#define TCS34727_CDATAL 0xB4

#define TCS34727_ENABLE_PON 0x01
#define TCS34727_ENABLE_AEN 0x02

struct ColorSensorData {
  uint8_t channel;
  uint8_t present;
  uint16_t clear;
  uint16_t red;
  uint16_t green;
  uint16_t blue;
};

class ColorSensor {
 public:
  static constexpr uint8_t num_sensors = 8;

  void Init();
  void ReadAll();
  void TCA9548A_SelectChannel(uint8_t channel);
  HAL_StatusTypeDef TCS34727_WriteReg(uint8_t reg, uint8_t value);
  HAL_StatusTypeDef TCS34727_ReadReg(uint8_t reg, uint8_t* data, uint16_t len);
  HAL_StatusTypeDef TCS34727_Init(void);
  HAL_StatusTypeDef TCS34727_ReadRGBC(ColorSensorData* out);

  void TurnOnLEDs();
  void TurnOffLEDs();

 private:
  ColorSensorData sensor_data[num_sensors];
};

#endif  // COLOR_SENSOR_H
