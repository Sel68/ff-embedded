#include "IMU.h"

#include "TaskManager.h"
#include "SpiTask.h"

static constexpr float GYRO_SENS_LSB_PER_DPS = 16.4f;  // 2000 dps
static constexpr float ACCEL_SENS_LSB_PER_G = 4096.f;  // 8g
static constexpr float G_TO_MS2 = 9.80665f;
static constexpr float DEG_TO_RAD = 0.0174533f;

uint8_t IMU::txData_reg[16] = {};
uint8_t IMU::rxData_reg[16] = {};

void IMU::SetGPIO() { HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_GPIO_Pin, GPIO_PIN_SET); }

void IMU::ResetGPIO() { HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_GPIO_Pin, GPIO_PIN_RESET); }

uint8_t IMU::ReadReg(SPI_HandleTypeDef* hspi, uint8_t reg) {
  txData_reg[0] = static_cast<uint8_t>(reg | SPI_READ_BIT);
  txData_reg[1] = 0x00;
  rxData_reg[0] = 0x00;
  rxData_reg[1] = 0x00;

  ResetGPIO();
  // SpiTransfer(txData_reg, rxData_reg, 2)
  HAL_SPI_TransmitReceive_DMA(hspi, txData_reg, rxData_reg, 2);
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // ISR wakes us;
  SetGPIO();

  return rxData_reg[1];
}
void IMU::WriteReg(SPI_HandleTypeDef* hspi, uint8_t reg, uint8_t data) {
  txData_reg[0] = static_cast<uint8_t>(reg | SPI_WRITE_BIT);
  txData_reg[1] = data;

  ResetGPIO();
  // SpiTransfer(txData_reg, nullptr, 2);
  HAL_SPI_Transmit_DMA(hspi, txData_reg, 2);
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  SetGPIO();
}

void IMU::ReadSensors(SPI_HandleTypeDef* hspi, int16_t* a, int16_t* g) {
  txData_reg[16] = {0};
  rxData_reg[16] = {0};

  txData_reg[0] = ICM42688_ACCEL_DATA_X1 | SPI_READ_BIT;

  ResetGPIO();
  // SpiTransfer(txData_reg, rxData_reg, 13);
  HAL_SPI_TransmitReceive_DMA(hspi, txData_reg, rxData_reg, 13);
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  SetGPIO();

  a[0] = (int16_t)((rxData_reg[1] << 8) | rxData_reg[2]);
  a[1] = (int16_t)((rxData_reg[3] << 8) | rxData_reg[4]);
  a[2] = (int16_t)((rxData_reg[5] << 8) | rxData_reg[6]);

  g[0] = (int16_t)((rxData_reg[7] << 8) | rxData_reg[8]);
  g[1] = (int16_t)((rxData_reg[9] << 8) | rxData_reg[10]);
  g[2] = (int16_t)((rxData_reg[11] << 8) | rxData_reg[12]);
}

bool IMU::IsNewDataAvailable() {
  // Is data ready?:   01000 = bit 3
  return ReadReg(&hspi4, ICM42688_INT_STATUS) & (1u << 3);
}

void IMU::Calibrate_Gyro(void) {
  // TODO: Calibrate once and then store it in flash. If you change to main board, it won't have it
  // in flash and will be picking bad values. So watch out

  float sumX = 0, sumY = 0, sumZ = 0;
  int numPoints = 1000;

  for (int i = 0; i < numPoints; i++) {
    UART_PRINTF("calibrating\r\n");
    ReadSensors(&hspi4, accel, gyro);
    sumX += (float)gyro[0] / GYRO_SENS_LSB_PER_DPS;
    sumY += (float)gyro[1] / GYRO_SENS_LSB_PER_DPS;
    sumZ += (float)gyro[2] / GYRO_SENS_LSB_PER_DPS;
    osDelay(pdMS_TO_TICKS(2));
  }

  gyroXOffset = sumX / (float)numPoints;
  gyroYOffset = sumY / (float)numPoints;
  gyroZOffset = sumZ / (float)numPoints;

  UART_PRINTF("Gyro Calibrated! Offsets - X:%.2f, Y:%.2f, Z:%.2f\r\n", gyroXOffset, gyroYOffset,
              gyroZOffset);
  osDelay(pdMS_TO_TICKS(1000));
}

void IMU::Init() {
  SetGPIO();
  WriteReg(&hspi4, ICM42688_DEVICE_CONFIG, 0x01);  // soft reset
  osDelay(pdMS_TO_TICKS(5));

  // Disable the I2C Interface
  WriteReg(&hspi4, ICM42688_INTF_CONFIG0, 0x33);

  osDelay(pdMS_TO_TICKS(100));
  imu_whoami = ReadReg(&hspi4, ICM42688_WHO_AM_I);

  if (imu_whoami != 0x47) {
    UART_PRINTF(COLOR_RED "IMU NOT FOUND. Halting." COLOR_RESET "\r\n");
    return;
  }

  WriteReg(&hspi4, ICM42688_GYRO_CONFIG0, 0x06);  // ±2000 dps

  // Bits [7,6,5] = 001 for 8g. Bit 4 unused (0). Bit 3,2,1,0 = 0110 for ODR 1Khz default
  // So, bits are 0010 and 0110 which is 2 and 6. Hence, 0x26
  WriteReg(&hspi4, ICM42688_ACCEL_CONFIG0, 0x26);  // ±8g

  // ACC UI FILT = 1 and GYRO_UI_FILT = 3
  WriteReg(&hspi4, ICM42688_GYRO_ACCEL_CONFIG0, 0x13);

  // bits [1,0] = gyro mode. bits [3,2] = acc mode. We use both. So 'F'. Bits [7:4] all zeros. Both
  // are in low noise mode
  WriteReg(&hspi4, ICM42688_PWR_MGMT0, 0x0F);
  osDelay(pdMS_TO_TICKS(50));

  // Interrupts
  WriteReg(&hspi4, ICM42688_INT_CONFIG, 0x03);
  uint8_t intCfg1 = ReadReg(&hspi4, ICM42688_INT_CONFIG1);
  intCfg1 &= ~(1u << 4);
  WriteReg(&hspi4, ICM42688_INT_CONFIG1, intCfg1);
  WriteReg(&hspi4, ICM42688_INT_SOURCE0, 0x08);

  tStart = HAL_GetTick();
  yawComp = 0.0f;
}

float IMU::ReadAll() {
  /* 1. Get precise time delta */
  uint32_t now = HAL_GetTick();
  float dt = (float)(now - tStart) / 1000.0f;
  tStart = now;
  if (dt <= 0.0f) dt = 0.001f;

  /* 2. Read Raw Hardware Data */
  ReadSensors(&hspi4, accel, gyro);

  // 3. Convert to SI units
  gyr_radDs[2] = (((float)gyro[2] / GYRO_SENS_LSB_PER_DPS) - gyroZOffset) * DEG_TO_RAD;

  // 4. Heading
  float gz_dps = ((float)gyro[2] / GYRO_SENS_LSB_PER_DPS) - gyroZOffset;
  yawComp += gz_dps * dt;
  if (yawComp >= 360.f) yawComp -= 360.f;
  if (yawComp < 0.f) yawComp += 360.f;

  // UART_PRINTF("Yaw Rate: % 2.2f. Yaw:%.2f\r\n", gyr_radDs[2], yawComp);

  return yawComp;
}

/*
  TODO:
  1. Make it interrupt based
  2. Disable the i2c interface
  3.

*/