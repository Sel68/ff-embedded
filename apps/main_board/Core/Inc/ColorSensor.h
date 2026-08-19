#ifndef COLOR_SENSOR_H
#define COLOR_SENSOR_H

#include <cstdint>

#include "main.h"
// #include "TaskManager.h"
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
//...................................................................................................
// Logical dot positions in the standard SSL pattern.
enum PatternPosition : uint8_t
{
  POS_C = 0,
  POS_TL,
  POS_TR,
  POS_BL,
  POS_BR
};

// Result of decoding the 5-dot pattern into team + robot ID, using the same
// magenta/yellow metric as TIGERs Mannheim's pattern_ident.c
// (github.com/TIGERs-Mannheim/Firmware, Apache-2.0).
struct RobotIdResult
{
  bool valid;         // false if any dot's signal was too weak/ambiguous
  bool blue_team;     // center dot color
  uint8_t pattern_id; // 0-15, from kColor2Id lookup
};
//....................................................................................................
class ColorSensor
{
public:
  // Matches the bit-bang test exactly: 5 sensors on mux channels 0-4, split
  // across 3 LEDs (LED1 -> {0,3}, LED2 -> {2,4}, LED3 -> {1}). See
  // ColorSensor.cpp for the group definitions and the LED-on -> read group
  // -> LED-off sequencing.
  static constexpr uint8_t num_sensors = 5;
  //..............
  // Physically-verified: kPositionChannel[POS_x] = mux channel for that
  // logical position. Sensor 0=TL, 1=Center, 2=BL, 3=BR, 4=TR.

  static constexpr uint8_t kPositionChannel[5] = {1, 0, 4, 2, 3};
  //................................
  void Init();
  void ReadAll();
  void TCA9548A_SelectChannel(uint8_t channel);
  HAL_StatusTypeDef TCS34727_WriteReg(uint8_t reg, uint8_t value);
  HAL_StatusTypeDef TCS34727_ReadReg(uint8_t reg, uint8_t *data, uint16_t len);
  HAL_StatusTypeDef TCS34727_Init(void);
  HAL_StatusTypeDef TCS34727_ReadRGBC(ColorSensorData *out);
  static PatternColor ClassifyColor(uint16_t c, uint16_t r, uint16_t g, uint16_t b);
  static const char *ColorName(PatternColor color);
  //.........
  void DetermineRobotId(RobotIdResult &result);
  RobotIdResult GetLastRobotId() const { return last_robot_id_; }
  //...........
  // Turns all 3 LEDs on/off together (kept for callers -- e.g. SensorTask --
  // that just want everything lit). ReadAll() internally does its own
  // per-group on/off cycling regardless of this state.
  void TurnOnLEDs();
  void TurnOffLEDs();

private:
  ColorSensorData sensor_data[num_sensors];
  RobotIdResult last_robot_id_ = {false, false, 0};
};

#endif // COLOR_SENSOR_H