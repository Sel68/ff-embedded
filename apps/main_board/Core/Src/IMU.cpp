#include "IMU.h"

// /* Redirect printf to UART8 */
// int __io_putchar(int ch) {
//   HAL_UART_Transmit(&huart8, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
//   return ch;
// }

void IMU::SetGPIO()
{
    HAL_GPIO_WritePin(IMU_GPIO_Port, IMU_LED1_Pin, GPIO_PIN_SET);
}

void IMU::ResetGPIO()
{
    HAL_GPIO_WritePin(IMU_GPIO_Port, IMU_LED1_Pin, GPIO_PIN_RESET);
}

uint8_t IMU::ReadReg(SPI_HandleTypeDef * hspi, uint8_t reg)
{
    uint8_t txData[2] = {static_cast<uint8_t>(reg | SPI_READ_BIT), 0x00};
    uint8_t rxData[2] = {0};    
    
    ResetGPIO();
    HAL_SPI_TransmitReceive(hspi, txData, rxData, 2, HAL_MAX_DELAY);
    SetGPIO();

    return rxData[1];
}
void IMU::WriteReg(SPI_HandleTypeDef * hspi, uint8_t reg, uint8_t data)
{
    uint8_t txData[2] = {static_cast<uint8_t>(reg | SPI_WRITE_BIT), data};

    ResetGPIO();
    HAL_SPI_Transmit(hspi, txData, 2, HAL_MAX_DELAY);
    SetGPIO();
}

void IMU::ReadSensors(SPI_HandleTypeDef * hspi, int16_t * a, int16_t * g)
{
    uint8_t txData[13] = {0};
    uint8_t rxData[13] = {0};

    txData[0] = ICM42688_ACCEL_DATA_X1 | SPI_READ_BIT;

    ResetGPIO();
    HAL_SPI_TransmitReceive(hspi, txData, rxData, 13, HAL_MAX_DELAY);
    SetGPIO();

    a[0] = (int16_t)((rxData[1] << 8) | rxData[2]);
    a[1] = (int16_t)((rxData[3] << 8) | rxData[4]);
    a[2] = (int16_t)((rxData[5] << 8) | rxData[6]);

    g[0] = (int16_t)((rxData[7] << 8) | rxData[8]);
    g[1] = (int16_t)((rxData[9] << 8) | rxData[10]);
    g[2] = (int16_t)((rxData[11] << 8) | rxData[12]);
}


void IMU::Calibrate_Gyro(void)
{
    osDelay(500);

    float sumX = 0, sumY = 0, sumZ = 0;
    int numPoints = 1000;

    for (int i = 0; i < numPoints; i++) {
        ReadSensors(&hspi4, accel, gyro);
        sumX += (float)gyro[0] / 16.4f;
        sumY += (float)gyro[1] / 16.4f;
        sumZ += (float)gyro[2] / 16.4f;
        osDelay(2);
    }

    gyroXOffset = sumX / (float)numPoints;
    gyroYOffset = sumY / (float)numPoints;
    gyroZOffset = sumZ / (float)numPoints;

    printf("Gyro Calibrated! Offsets - X:%.2f, Y:%.2f, Z:%.2f\r\n",
           gyroXOffset, gyroYOffset, gyroZOffset);
    osDelay(1000);
}

void IMU::Init()
{ 
  SetGPIO();
  osDelay(100);
  imu_whoami = ReadReg(&hspi4, ICM42688_WHO_AM_I);
  if(imu_whoami == 0x47) {
      /* 1. Wake up Gyro and Accel */
      WriteReg(&hspi4, ICM42688_PWR_MGMT0, 0x0F);
      osDelay(50);

      /* 2. Configure Full Scale Ranges */
      WriteReg(&hspi4, ICM42688_GYRO_CONFIG0, 0x00);   // ±2000 dps
      WriteReg(&hspi4, ICM42688_ACCEL_CONFIG0, 0x60);  // ±2g

      /* 3. Configure Hardware Low Pass Filter */
      WriteReg(&hspi4, ICM42688_GYRO_CONFIG1, 0x05);   // 16Hz LPF
      WriteReg(&hspi4, ICM42688_ACCEL_CONFIG1, 0x05);  // 16Hz LPF
  } else {
      UART_PRINTF("\r\nNot Working");
      printf("IMU NOT FOUND. Halting.\r\n");
      while(1);
  }
}

void IMU::ReadAll()
{
    char line[80];

    /* 1. Get precise time delta */
    uint32_t now = HAL_GetTick();
    float dt = (float)(now - tStart) / 1000.0f;
    tStart = now;
    if (dt <= 0.0f) dt = 0.001f;

    /* 2. Read Raw Hardware Data */
    ReadSensors(&hspi4, accel, gyro);

    /* 3. Convert to Physics Units */
    float Ax_g = (float)accel[0] / 16384.0f;
    float Ay_g = (float)accel[1] / 16384.0f;
    float Az_g = (float)accel[2] / 16384.0f;

    /* 4. Convert and Apply Drift Calibration (Gyro) */
    float Gx_dps = ((float)gyro[0] / 16.4f) - gyroXOffset;
    float Gy_dps = ((float)gyro[1] / 16.4f) - gyroYOffset;
    float Gz_dps = ((float)gyro[2] / 16.4f) - gyroZOffset;

    /* 5. Software Moving Average (Circular Buffer) */
    ax_hist[ma_idx] = Ax_g;
    ay_hist[ma_idx] = Ay_g;
    az_hist[ma_idx] = Az_g;

    gx_hist[ma_idx] = Gx_dps;
    gy_hist[ma_idx] = Gy_dps;
    gz_hist[ma_idx] = Gz_dps;

    ma_idx = (ma_idx + 1) % MA_WINDOW;

    float ax_avg = 0, ay_avg = 0, az_avg = 0;
    float gx_avg = 0, gy_avg = 0, gz_avg = 0;

    for(int i = 0; i < MA_WINDOW; i++) {
        ax_avg += ax_hist[i];
        ay_avg += ay_hist[i];
        az_avg += az_hist[i];
        gx_avg += gx_hist[i];
        gy_avg += gy_hist[i];
        gz_avg += gz_hist[i];
    }

    ax_avg /= MA_WINDOW;
    ay_avg /= MA_WINDOW;
    az_avg /= MA_WINDOW;
    gx_avg /= MA_WINDOW;
    gy_avg /= MA_WINDOW;
    gz_avg /= MA_WINDOW;

    /* 6. Calculate Absolute Angle from Smoothed Accelerometer Data */
    float pitchRAW = atan2f(ay_avg, sqrtf(az_avg * az_avg + ax_avg * ax_avg)) * 180.0f / M_PI;
    float rollRAW  = atan2f(ax_avg, sqrtf(az_avg * az_avg + ay_avg * ay_avg)) * 180.0f / M_PI;

    /* 7. Apply Complementary Filter and integrate Yaw */
    float alpha = 0.75f;

    // We fuse the integrated gyro average with the raw accel average
    pitchComp = (alpha * (pitchComp + (gx_avg * dt))) + ((1.0f - alpha) * pitchRAW);
    rollComp  = (alpha * (rollComp  + (gy_avg * dt))) + ((1.0f - alpha) * rollRAW);

    // Pure integration for Yaw
    yawComp += (gz_avg * dt);

    int roll_i  = (int)rollComp;
    int roll_d  = (int)(fabsf(rollComp  - roll_i)  * 100);

    int pitch_i = (int)pitchComp;
    int pitch_d = (int)(fabsf(pitchComp - pitch_i) * 100);

    int yaw_i   = (int)yawComp;
    int yaw_d   = (int)(fabsf(yawComp   - yaw_i)   * 100);

    snprintf(line, sizeof(line),
        "Roll:%d.%02d, Pitch:%d.%02d, Yaw:%d.%02d\r\n",
        roll_i, roll_d,
        pitch_i, pitch_d,
        yaw_i, yaw_d);

    HAL_UART_Transmit(&huart8, (uint8_t*)line, strlen(line), 100);

    osDelay(10);
}
