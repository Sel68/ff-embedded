#ifndef COLOR_SENSOR_H
#define COLOR_SENSOR_H

#include <cstdint>

#include "main.h"
#include "usart.h"

// Bit-banged I2C on COLOR_I2C_SDA_Pin/COLOR_I2C_SCL_Pin (PG6/PG5) and 3 LEDs
// on COLOR_LED1/2/3_Pin (PG4/PG3/PG2)
#define TCA9548A_ADDR (0x70 << 1)
#define TCS34727_ADDR (0x29 << 1)

#define TCS34727_ENABLE 0x80
#define TCS34727_ATIME 0x81
#define TCS34727_CONTROL 0x8F
#define TCS34727_CDATAL 0xB4

#define TCS34727_ENABLE_PON 0x01
#define TCS34727_ENABLE_AEN 0x02

struct ColorSensorData
{
  uint8_t channel;
  uint8_t present;
  uint16_t clear;
  uint16_t red;
  uint16_t green;
  uint16_t blue;
};

// TODO: For completeness remove hardcoded colours
// RoboCup SSL pattern colors: 4 ID dots are PINK/GREEN, center team dot is
// BLUE/YELLOW. UNKNOWN covers background/black or anything that doesn't
// clearly match one of the 4 pattern colors.

enum class PatternColor
{
  UNKNOWN,
  PINK,
  GREEN,
  BLUE,
  YELLOW
};

enum PatternPosition : uint8_t
{
  POS_C  = 0,
  POS_TL = 1,
  POS_TR = 2,
  POS_BL = 3,
  POS_BR = 4
};

struct RobotIdResult
{
  bool valid;         // 0: weak/ambigouos detection, 1: clear detection
  bool blue_team;     // center dot
  uint8_t pattern_id; // 0-15, from kColor2Id lookup
};
//....................................................................................................
class ColorSensor
{
public:
  // Matches the bit-bang test exactly: 5 sensors on mux channels 0-4, split
  // across 3 LEDs (LED1 -> {0,3}, LED2 -> {2,4}, LED3 -> {1}).
  static constexpr uint8_t num_sensors = 5;
  
  // logical position. Sensor 0=TL, 1=Center, 2=BL, 3=BR, 4=TR.

  static constexpr uint8_t kPositionChannel[5] = {1, 0, 4, 2, 3};
  
  void Init();
  void ReadAll();
  void TCA9548A_SelectChannel(uint8_t channel);
  HAL_StatusTypeDef TCS34727_WriteReg(uint8_t reg, uint8_t value);
  HAL_StatusTypeDef TCS34727_ReadReg(uint8_t reg, uint8_t *data, uint16_t len);
  HAL_StatusTypeDef TCS34727_Init(void);
  HAL_StatusTypeDef TCS34727_ReadRGBC(ColorSensorData *out);
  static PatternColor ClassifyColor(uint16_t c, uint16_t r, uint16_t g, uint16_t b);
  static const char *ColorName(PatternColor color);
  
  void DetermineRobotId(RobotIdResult &result);
  RobotIdResult GetLastRobotId() const { return last_robot_id_; }

private:
  ColorSensorData sensor_data[num_sensors];
  RobotIdResult last_robot_id_ = {false, false, 0};
};

#endif // COLOR_SENSOR_H