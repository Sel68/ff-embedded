#include "TaskManager.h"
#include "ColorSensor.h"

// ===================== Bit-banged I2C (PG6 = SDA, PG5 = SCL) =====================
static inline void ColorI2C_DelayUs(uint32_t us)
{
  uint32_t start = TIM2->CNT;
  while ((uint32_t)(TIM2->CNT - start) < us)
  {
  }
}

static inline void ColorI2C_SDA_High()
{
  HAL_GPIO_WritePin(COLOR_I2C_GPIO_Port, COLOR_I2C_SDA_Pin, GPIO_PIN_SET);
}
static inline void ColorI2C_SDA_Low()
{
  HAL_GPIO_WritePin(COLOR_I2C_GPIO_Port, COLOR_I2C_SDA_Pin, GPIO_PIN_RESET);
}
static inline void ColorI2C_SCL_High()
{
  HAL_GPIO_WritePin(COLOR_I2C_GPIO_Port, COLOR_I2C_SCL_Pin, GPIO_PIN_SET);
}
static inline void ColorI2C_SCL_Low()
{
  HAL_GPIO_WritePin(COLOR_I2C_GPIO_Port, COLOR_I2C_SCL_Pin, GPIO_PIN_RESET);
}
static inline uint8_t ColorI2C_SDA_Read()
{
  return HAL_GPIO_ReadPin(COLOR_I2C_GPIO_Port, COLOR_I2C_SDA_Pin);
}

// ClainBus frees the bus and sets both lines high (idle state). It should be called before any I2C transaction.
static void ColorI2C_ClaimBus()
{
  ColorI2C_SDA_High();
  ColorI2C_SCL_High();
  ColorI2C_DelayUs(5);
}

static void ColorI2C_Start()
{
  ColorI2C_SDA_High();
  ColorI2C_SCL_High();
  ColorI2C_DelayUs(5);
  ColorI2C_SDA_Low();
  ColorI2C_DelayUs(5);
  ColorI2C_SCL_Low();
  ColorI2C_DelayUs(5);
}

static void ColorI2C_Stop()
{
  ColorI2C_SDA_Low();
  ColorI2C_DelayUs(5);
  ColorI2C_SCL_High();
  ColorI2C_DelayUs(5);
  ColorI2C_SDA_High();
  ColorI2C_DelayUs(5);
}

static void ColorI2C_WriteBit(uint8_t bit)
{
  if (bit)
    ColorI2C_SDA_High();
  else
    ColorI2C_SDA_Low();
  ColorI2C_DelayUs(3); // setup time
  ColorI2C_SCL_High();
  ColorI2C_DelayUs(5); // slave samples SDA here
  ColorI2C_SCL_Low();
  ColorI2C_DelayUs(3);
}

static uint8_t ColorI2C_ReadBit()
{
  ColorI2C_SDA_High(); // release SDA
  ColorI2C_DelayUs(5);
  ColorI2C_SCL_High();
  ColorI2C_DelayUs(20);
  uint8_t bit = ColorI2C_SDA_Read();
  ColorI2C_SCL_Low();
  ColorI2C_DelayUs(5);
  return bit;
}

// Returns ACK/NACK: 0 = ACK (slave responded), 1 = NACK.
static uint8_t ColorI2C_WriteByte(uint8_t byte)
{
  for (int i = 7; i >= 0; i--)
  {
    ColorI2C_WriteBit((byte >> i) & 0x01);
  }
  return ColorI2C_ReadBit();
}

// ack=1 to send ACK after the read (more bytes follow), 0 for NACK (last byte).
static uint8_t ColorI2C_ReadByte(uint8_t ack)
{
  uint8_t byte = 0;
  for (int i = 7; i >= 0; i--)
  {
    byte |= (ColorI2C_ReadBit() << i);
  }
  ColorI2C_WriteBit(ack ? 0 : 1);
  return byte;
}

// Mirrors HAL_I2C_IsDeviceReady's true/false contract for a single-trial probe.
static uint8_t ColorI2C_IsDeviceReady(uint8_t addr_8bit)
{
  ColorI2C_Start();
  uint8_t ack = ColorI2C_WriteByte(addr_8bit);
  ColorI2C_Stop();
  return ack == 0;
}
// ===================================================================================

// ===================== LED Sequenctial Logic =====================
// LED1 -> sensors 0 & 3, LED2 -> sensors 2 & 4, LED3 -> sensor 1 alone. Each LED is turned on right
// before its group is read and off right after, instead of all 3 LEDs staying on for the whole cycle.

static const uint8_t kLed1Channels[] = {0, 3};
static const uint8_t kLed2Channels[] = {2, 4};
static const uint8_t kLed3Channels[] = {1};

static inline void ColorLED_On(uint16_t led_pin)
{
  HAL_GPIO_WritePin(COLOR_LED_GPIO_Port, led_pin, GPIO_PIN_RESET); // active-low
}
static inline void ColorLED_Off(uint16_t led_pin)
{
  HAL_GPIO_WritePin(COLOR_LED_GPIO_Port, led_pin, GPIO_PIN_SET);
}
// =====================================================================================

void ColorSensor::Init()
{
  ColorI2C_ClaimBus();
  // UART_PRINTF("[Init] claimed bus\r\n");

  TCA9548A_SelectChannel(0xFF); // Disable all channels first
  // UART_PRINTF("[Init] selected 0xFF\r\n");
  osDelay(pdMS_TO_TICKS(10));

  // Probe each group under its own LED, same grouping ReadAll() reads with.
  const struct
  {
    uint16_t led_pin;
    const uint8_t *channels;
    uint8_t count;
  } groups[] = {
      {COLOR_LED1_Pin, kLed1Channels, sizeof(kLed1Channels) / sizeof(kLed1Channels[0])},
      {COLOR_LED2_Pin, kLed2Channels, sizeof(kLed2Channels) / sizeof(kLed2Channels[0])},
      {COLOR_LED3_Pin, kLed3Channels, sizeof(kLed3Channels) / sizeof(kLed3Channels[0])},
  };

  for (const auto &group : groups)
  {
    ColorLED_On(group.led_pin);
    // UART_PRINTF("[Init] LED on, pin=%d\r\n", group.led_pin);

    for (uint8_t g = 0; g < group.count; g++)
    {
      uint8_t i = group.channels[g];

      sensor_data[i].channel = i;
      sensor_data[i].present = 0;
      sensor_data[i].clear = 0;
      sensor_data[i].red = 0;
      sensor_data[i].green = 0;
      sensor_data[i].blue = 0;

      TCA9548A_SelectChannel(i);
      osDelay(pdMS_TO_TICKS(10));

      for (uint8_t retry = 0; retry < 3; retry++)
      {
        if (ColorI2C_IsDeviceReady(TCS34727_ADDR))
        {
          if (TCS34727_Init() == HAL_OK)
            sensor_data[i].present = 1;
          break;
        }
        osDelay(pdMS_TO_TICKS(5));
      }

      TCA9548A_SelectChannel(0xFF);
      osDelay(pdMS_TO_TICKS(5));
    }

    ColorLED_Off(group.led_pin);
  }

  osDelay(pdMS_TO_TICKS(60)); // Wait for first integration cycle
}

void ColorSensor::ReadAll()
{
  ColorI2C_ClaimBus();

  char line[80];

  auto read_channel = [&](uint8_t i)
  {
    TCA9548A_SelectChannel(0xFF);
    osDelay(pdMS_TO_TICKS(2));
    TCA9548A_SelectChannel(i);
    osDelay(pdMS_TO_TICKS(10));

    if (sensor_data[i].present)
    {
      if (TCS34727_ReadRGBC(&sensor_data[i]) == HAL_OK)
      {

        PatternColor pc = ClassifyColor(sensor_data[i].clear, sensor_data[i].red,
                                        sensor_data[i].green, sensor_data[i].blue);
        UART_PRINTF("Sensor %d: C=%u R=%u G=%u B=%u [%s]\r\n", i, sensor_data[i].clear,
                    sensor_data[i].red, sensor_data[i].green, sensor_data[i].blue, ColorName(pc));
      }
      else
      {
        sensor_data[i].present = 0; // Mark offline, re-detect next cycle
      }
    }
    else
    {
      // Keep retrying absent channels every read cycle
      if (ColorI2C_IsDeviceReady(TCS34727_ADDR))
      {
        if (TCS34727_Init() == HAL_OK)
        {
          sensor_data[i].present = 1;
          osDelay(pdMS_TO_TICKS(60));
        }
      }
    }
  };

  /* ---- LED1 ON -> Sensor 0 & Sensor 3 -> LED1 OFF ---- */
  ColorLED_On(COLOR_LED1_Pin);
  for (uint8_t ch : kLed1Channels)
    read_channel(ch);
  ColorLED_Off(COLOR_LED1_Pin);

  /* ---- LED2 ON -> Sensor 2 & Sensor 4 -> LED2 OFF ---- */
  ColorLED_On(COLOR_LED2_Pin);
  for (uint8_t ch : kLed2Channels)
    read_channel(ch);
  ColorLED_Off(COLOR_LED2_Pin);

  /* ---- LED3 ON -> Sensor 1 -> LED3 OFF ---- */
  ColorLED_On(COLOR_LED3_Pin);
  for (uint8_t ch : kLed3Channels)
    read_channel(ch);
  ColorLED_Off(COLOR_LED3_Pin);

  TCA9548A_SelectChannel(0xFF); // Disable all when done
}

void ColorSensor::TCA9548A_SelectChannel(uint8_t channel)
{
  uint8_t config = (channel > 7) ? 0x00 : (uint8_t)(1 << channel);
  ColorI2C_Start();
  ColorI2C_WriteByte(TCA9548A_ADDR);
  ColorI2C_WriteByte(config);
  ColorI2C_Stop();
}

HAL_StatusTypeDef ColorSensor::TCS34727_WriteReg(uint8_t reg, uint8_t value)
{
  ColorI2C_Start();
  uint8_t ack1 = ColorI2C_WriteByte(TCS34727_ADDR);
  uint8_t ack2 = ColorI2C_WriteByte(reg);
  uint8_t ack3 = ColorI2C_WriteByte(value);
  ColorI2C_Stop();
  return (ack1 == 0 && ack2 == 0 && ack3 == 0) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef ColorSensor::TCS34727_ReadReg(uint8_t reg, uint8_t *data, uint16_t len)
{
  ColorI2C_Start();
  if (ColorI2C_WriteByte(TCS34727_ADDR) != 0)
  {
    ColorI2C_Stop();
    return HAL_ERROR;
  }
  if (ColorI2C_WriteByte(reg) != 0)
  {
    ColorI2C_Stop();
    return HAL_ERROR;
  }

  ColorI2C_Start(); // repeated start
  if (ColorI2C_WriteByte(TCS34727_ADDR | 0x01) != 0)
  {
    ColorI2C_Stop();
    return HAL_ERROR;
  }

  for (uint16_t i = 0; i < len; i++)
  {
    uint8_t is_last_byte = (i == (uint16_t)(len - 1));
    data[i] = ColorI2C_ReadByte(!is_last_byte); // ACK all but the last byte
  }
  ColorI2C_Stop();

  return HAL_OK;
}

HAL_StatusTypeDef ColorSensor::TCS34727_Init(void)
{
  if (TCS34727_WriteReg(TCS34727_ENABLE, TCS34727_ENABLE_PON) != HAL_OK)
    return HAL_ERROR;
  osDelay(pdMS_TO_TICKS(3));

  if (TCS34727_WriteReg(TCS34727_ENABLE, TCS34727_ENABLE_PON | TCS34727_ENABLE_AEN) != HAL_OK)
    return HAL_ERROR;

  TCS34727_WriteReg(TCS34727_ATIME, 0xC0);   // ~50ms integration time
  TCS34727_WriteReg(TCS34727_CONTROL, 0x04); // 1x gain

  return HAL_OK;
}

HAL_StatusTypeDef ColorSensor::TCS34727_ReadRGBC(ColorSensorData *out)
{
  uint8_t raw[8];
  if (TCS34727_ReadReg(TCS34727_CDATAL, raw, 8) != HAL_OK)
    return HAL_ERROR;

  out->clear = (uint16_t)((raw[1] << 8) | raw[0]);
  out->red = (uint16_t)((raw[3] << 8) | raw[2]);
  out->green = (uint16_t)((raw[5] << 8) | raw[4]);
  out->blue = (uint16_t)((raw[7] << 8) | raw[6]);
  return HAL_OK;
}

PatternColor ColorSensor::ClassifyColor(uint16_t c, uint16_t r, uint16_t g, uint16_t b)
{
  if (c < 20)
    return PatternColor::UNKNOWN;

  float sum = (float)r + (float)g + (float)b;
  if (sum < 1.0f)
    return PatternColor::UNKNOWN;

  float rf = r / sum;
  float gf = g / sum;
  float bf = b / sum;

  if (gf > rf && gf > bf && gf > 0.42f)
    return PatternColor::GREEN;

  if (bf > rf && bf > gf && bf > 0.42f)
    return PatternColor::BLUE;

  if (rf > 0.30f && gf > 0.30f && bf < 0.25f)
    return PatternColor::YELLOW;

  if (rf > gf && bf > gf && rf > 0.35f)
    return PatternColor::PINK;

  return PatternColor::UNKNOWN;
}

const char *ColorSensor::ColorName(PatternColor color)
{
  switch (color)
  {
  case PatternColor::PINK:
    return "PINK";
  case PatternColor::GREEN:
    return "GREEN";
  case PatternColor::BLUE:
    return "BLUE";
  case PatternColor::YELLOW:
    return "YELLOW";
  default:
    return "UNKNOWN";
  }
}
// TIGERs Mannheim's verified 4-bit outer-pattern -> robot ID table
// (source: github.com/TIGERs-Mannheim/Firmware, src/shared/module/pattern_ident.c,
// Apache-2.0). Index bit0=TL, bit1=TR, bit2=BL, bit3=BR (1=pink, 0=green).
static const uint8_t kColor2Id[16] = {
    8,
    14,
    12,
    10,
    6,
    7,
    5,
    4,
    2,
    3,
    1,
    0,
    11,
    15,
    13,
    9,
};

// TUNE THESE: how far a chromaticity ratio has to lean pink/green (outer
// dots) or yellow/blue (center dot) before we trust the call. Print the
// magentaness/yellowness values below over a few known-color test reads
// and set these just under the smallest confident value you see.
static constexpr float kCenterThreshold = 0.05f;
static constexpr float kOuterThreshold = 0.05f;
static constexpr uint16_t kMinClear = 20; // below this, treat as "no signal"

// Same magenta/yellow metric as TIGERs' determinePatternId(), applied to
// our raw C/R/G/B (normalized by the sensor's own clear channel).
static void ComputeBlobMetrics(const ColorSensorData &d, float *magentaness, float *yellowness)
{
  float clear = (d.clear > 0) ? (float)d.clear : 1.0f;
  float rf = d.red / clear;
  float gf = d.green / clear;
  float bf = d.blue / clear;

  float magenta = (rf + bf) * 0.5f;
  float yellow = (rf + gf) * 0.5f;

  *magentaness = magenta - gf; // >0 => pink, <0 => green
  *yellowness = yellow - bf;   // >0 => yellow, <0 => blue (verify sign against a known dot!)
}

RobotIdResult ColorSensor::DetermineRobotId()
{
  RobotIdResult result = {false, false, 0};
  uint8_t bad_blobs = 0;
  uint8_t color_id = 0;
  bool blue_team = false;

  // ---- Center dot: team color ----
  const ColorSensorData &center = sensor_data[kPositionChannel[POS_C]];
  float center_magentaness, center_yellowness;
  ComputeBlobMetrics(center, &center_magentaness, &center_yellowness);

  if (!center.present || center.clear < kMinClear)
  {
    bad_blobs |= (1 << POS_C);
  }
  else if (center_yellowness > kCenterThreshold)
  {
    blue_team = false; // reads yellow -- flip these two branches if your
                       // board's actual blue/yellow dots come out swapped
  }
  else if (center_yellowness < -kCenterThreshold)
  {
    blue_team = true;
  }
  else
  {
    bad_blobs |= (1 << POS_C);
  }

  UART_PRINTF("[RobotId] C: clear=%u Y=%.3f\r\n", center.clear, center_yellowness);

  // ---- 4 outer dots: TL=bit0, TR=bit1, BL=bit2, BR=bit3 ----
  static const PatternPosition kOuterOrder[4] = {POS_TL, POS_TR, POS_BL, POS_BR};
  static const char *kOuterName[4] = {"TL", "TR", "BL", "BR"};

  for (uint8_t i = 0; i < 4; i++)
  {
    const ColorSensorData &d = sensor_data[kPositionChannel[kOuterOrder[i]]];
    float magentaness, yellowness;
    ComputeBlobMetrics(d, &magentaness, &yellowness);

    UART_PRINTF("[RobotId] %s: clear=%u M=%.3f\r\n", kOuterName[i], d.clear, magentaness);

    if (!d.present || d.clear < kMinClear)
    {
      bad_blobs |= (1 << (i + 1));
    }
    else if (magentaness > kOuterThreshold)
    {
      color_id |= (1 << i); // pink
    }
    else if (magentaness < -kOuterThreshold)
    {
      // green -- bit stays 0
    }
    else
    {
      bad_blobs |= (1 << (i + 1));
    }
  }

  if (bad_blobs == 0)
  {
    result.valid = true;
    result.blue_team = blue_team;
    result.pattern_id = kColor2Id[color_id];
  }

  UART_PRINTF("[RobotId] %s ID=%u bad_blobs=0x%02X\r\n",
              result.valid ? (result.blue_team ? "BLUE" : "YELLOW") : "INVALID",
              result.pattern_id, bad_blobs);

  last_robot_id_ = result; // store it
  return result;
}