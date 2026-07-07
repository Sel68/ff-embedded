#include "TaskManager.h"
#include "ColorSensor.h"

void ColorSensor::Init() {
  TCA9548A_SelectChannel(0xFF);  // Disable all channels first
  osDelay(pdMS_TO_TICKS(10));

  for (uint8_t i = 0; i < num_sensors; i++) {
    sensor_data[i].channel = i;
    sensor_data[i].present = 0;
    sensor_data[i].clear = 0;
    sensor_data[i].red = 0;
    sensor_data[i].green = 0;
    sensor_data[i].blue = 0;

    TCA9548A_SelectChannel(i);
    osDelay(pdMS_TO_TICKS(10));

    for (uint8_t retry = 0; retry < 3; retry++) {
      if (HAL_I2C_IsDeviceReady(&hi2c2, TCS34727_ADDR, 3, 20) == HAL_OK) {
        if (TCS34727_Init() == HAL_OK) sensor_data[i].present = 1;
        break;
      }
      osDelay(pdMS_TO_TICKS(5));
    }

    TCA9548A_SelectChannel(0xFF);
    osDelay(pdMS_TO_TICKS(5));
  }

  osDelay(pdMS_TO_TICKS(60));  // Wait for first integration cycle
}

void ColorSensor::TurnOnLEDs() {
  HAL_GPIO_WritePin(COLOR_DET_GPIO_Port,
                    COLOR_DET_LED1_Pin | COLOR_DET_LED2_Pin | COLOR_DET_LED3_Pin, GPIO_PIN_RESET);
}

void ColorSensor::TurnOffLEDs() {
  HAL_GPIO_WritePin(COLOR_DET_GPIO_Port,
                    COLOR_DET_LED1_Pin | COLOR_DET_LED2_Pin | COLOR_DET_LED3_Pin, GPIO_PIN_SET);
}

void ColorSensor::ReadAll() {
  char line[80];

  for (uint8_t i = 0; i < num_sensors; i++) {
    TCA9548A_SelectChannel(0xFF);
    osDelay(pdMS_TO_TICKS(2));
    TCA9548A_SelectChannel(i);
    osDelay(pdMS_TO_TICKS(10));

    if (sensor_data[i].present) {
      if (TCS34727_ReadRGBC(&sensor_data[i]) == HAL_OK) {
        // Format the values as "r,g,b\r\n"
        snprintf(line, sizeof(line), "%u,%u,%u\r\n", sensor_data[i].red, sensor_data[i].green,
                 sensor_data[i].blue);

        // Transmit the string over UART8
        HAL_UART_Transmit(&huart8, (uint8_t*)line, strlen(line), 100);
      } else {
        sensor_data[i].present = 0;  // Mark offline, re-detect next cycle
      }
    } else {
      // Keep retrying absent channels every read cycle
      if (HAL_I2C_IsDeviceReady(&hi2c2, TCS34727_ADDR, 3, 20) == HAL_OK) {
        if (TCS34727_Init() == HAL_OK) {
          sensor_data[i].present = 1;
          osDelay(pdMS_TO_TICKS(60));
        }
      }
    }
  }

  TCA9548A_SelectChannel(0xFF);  // Disable all when done
}

void ColorSensor::TCA9548A_SelectChannel(uint8_t channel) {
  uint8_t config = (channel > 7) ? 0x00 : (uint8_t)(1 << channel);
  HAL_I2C_Master_Transmit(&hi2c2, TCA9548A_ADDR, &config, 1, 10);
}

HAL_StatusTypeDef ColorSensor::TCS34727_WriteReg(uint8_t reg, uint8_t value) {
  uint8_t buf[2] = {reg, value};
  return HAL_I2C_Master_Transmit(&hi2c2, TCS34727_ADDR, buf, 2, 10);
}

HAL_StatusTypeDef ColorSensor::TCS34727_ReadReg(uint8_t reg, uint8_t* data, uint16_t len) {
  if (HAL_I2C_Master_Transmit(&hi2c2, TCS34727_ADDR, &reg, 1, 10) != HAL_OK) return HAL_ERROR;
  return HAL_I2C_Master_Receive(&hi2c2, TCS34727_ADDR, data, len, 10);
}

HAL_StatusTypeDef ColorSensor::TCS34727_Init(void) {
  if (TCS34727_WriteReg(TCS34727_ENABLE, TCS34727_ENABLE_PON) != HAL_OK) return HAL_ERROR;
  osDelay(pdMS_TO_TICKS(3));

  if (TCS34727_WriteReg(TCS34727_ENABLE, TCS34727_ENABLE_PON | TCS34727_ENABLE_AEN) != HAL_OK)
    return HAL_ERROR;

  TCS34727_WriteReg(TCS34727_ATIME, 0xEB);    // ~50ms integration time
  TCS34727_WriteReg(TCS34727_CONTROL, 0x00);  // 1x gain

  return HAL_OK;
}

HAL_StatusTypeDef ColorSensor::TCS34727_ReadRGBC(ColorSensorData* out) {
  uint8_t raw[8];
  if (TCS34727_ReadReg(TCS34727_CDATAL, raw, 8) != HAL_OK) return HAL_ERROR;

  out->clear = (uint16_t)((raw[1] << 8) | raw[0]);
  out->red = (uint16_t)((raw[3] << 8) | raw[2]);
  out->green = (uint16_t)((raw[5] << 8) | raw[4]);
  out->blue = (uint16_t)((raw[7] << 8) | raw[6]);
  return HAL_OK;
}