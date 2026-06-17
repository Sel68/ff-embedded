#include "Magnetometer.h"

void MAG::SetGPIO() { HAL_GPIO_WritePin(MAG_GPIO_Port, MAG_LED1_Pin, GPIO_PIN_SET); }

void MAG::ResetGPIO() { HAL_GPIO_WritePin(MAG_GPIO_Port, MAG_LED1_Pin, GPIO_PIN_RESET); }

void MAG::WriteReg(uint8_t reg, uint8_t val) {
  uint8_t buf[2];
  buf[0] = reg & 0x7F;  // write
  buf[1] = val;

  ResetGPIO();
  HAL_SPI_Transmit(&hspi4, buf, 2, HAL_MAX_DELAY);
  SetGPIO();
  osDelay(10);
}

uint8_t MAG::WhoAmI() {
  uint8_t id = ReadReg(LIS3MDL_WHO_AM_I_REG);
  UART_PRINTF("[Mag::WhoAmI]: Who Am I = 0x%02x\r\n", id);
  if (id != LIS3MDL_WHOAMI_VALUE) {
    while (1) {
      UART_PRINTF("[Mag::WhoAmI]: ERROR!\r\n");
      osDelay(500);
    }
  }
  return id;
}

uint8_t MAG::ReadReg(uint8_t reg) {
  // char line[80];
  uint8_t txBuf[2];
  uint8_t rxBuf[2];

  txBuf[0] = reg | 0x80;
  txBuf[1] = 0x00;

  ResetGPIO();
  HAL_SPI_TransmitReceive(&hspi4, txBuf, rxBuf, 2, HAL_MAX_DELAY);
  SetGPIO();

  // snprintf(line, sizeof(line), "rx[1] 0x%02X: ,rx[0] 0x%02X: , tx[1] 0x%02X: , tx[0] 0x%02X:
  // \r\n", rxBuf[1], rxBuf[0], txBuf[1], txBuf[0]); HAL_UART_Transmit(&huart8, (uint8_t*)line,
  // strlen(line), 100);
  osDelay(10);
  return rxBuf[1];
}

void MAG::ReadMulti(uint8_t reg, uint8_t* data, uint8_t len) {
  uint8_t tx[8] = {0};
  uint8_t rx[8] = {0};

  tx[0] = reg | 0xC0;  // read + auto increment

  ResetGPIO();
  HAL_SPI_TransmitReceive(&hspi4, tx, rx, len + 1, HAL_MAX_DELAY);
  SetGPIO();

  for (uint8_t i = 0; i < len; ++i) {
    data[i] = rx[i + 1];
  }
}

void MAG::Init(void) {
  /* CTRL_REG1: Ultra-high-performance X/Y, ODR = 80Hz */
  WriteReg(LIS3MDL_CTRL_REG1, 0xFE);
  UART_PRINTF("Read Reg LIS3MDL_CTRL_REG1 : 0x%02X\r\n ", ReadReg(LIS3MDL_CTRL_REG1));

  /* CTRL_REG2: Full-scale ±4 gauss */
  WriteReg(LIS3MDL_CTRL_REG2, 0x00);
  UART_PRINTF("Read Reg LIS3MDL_CTRL_REG2: 0x%02X\r\n", ReadReg(LIS3MDL_CTRL_REG2));

  /* CTRL_REG3: Continuous conversion mode */
  WriteReg(LIS3MDL_CTRL_REG3, 0x00);
  UART_PRINTF("Read Reg LIS3MDL_CTRL_REG3: 0x%02X\r\n", ReadReg(LIS3MDL_CTRL_REG3));

  /* CTRL_REG4: Ultra-high-performance Z */
  WriteReg(LIS3MDL_CTRL_REG4, 0x0C);
  UART_PRINTF("Read Reg LIS3MDL_CTRL_REG4: 0x%02X\r\n", ReadReg(LIS3MDL_CTRL_REG4));

  /* CTRL_REG5: ... */
  WriteReg(LIS3MDL_CTRL_REG5, 0x40);
  UART_PRINTF("Read Reg LIS3MDL_CTRL_REG5: 0x%02X\r\n", ReadReg(LIS3MDL_CTRL_REG5));
}

bool MAG::NewData(uint8_t* rx) {
  uint8_t tx[8] = {0};
  tx[0] = LIS3_STATUS_REG | 0xC0;

  ResetGPIO();
  HAL_SPI_TransmitReceive(&hspi4, tx, rx, 8, HAL_MAX_DELAY);
  SetGPIO();

  if ((rx[1] & 0x07) == 0) {
    UART_PRINTF(COLOR_RED "[MAG::NewData]: DATA NOT AVAILABLE" COLOR_RESET "\r\n");
    return false;
  }
  return true;
}

void MAG::ReadMag() {
  uint8_t rx[8];

  if (!NewData(rx)) return;

  /*
    Magnetic Field (G) = Raw / Sensitivity
    1 G = 100 uT

    Field (uT) = 100 * Raw / Sensitivity

  */

  int16_t x_ = (int16_t)(rx[3] << 8 | rx[2]);
  int16_t y_ = (int16_t)(rx[5] << 8 | rx[4]);
  int16_t z_ = (int16_t)(rx[7] << 8 | rx[6]);

  data.x = ((float)x_ * 100 / LIS3_LSB_PER_GAUSS - mag_offset[0]) * mag_scale[0];
  data.y = ((float)y_ * 100 / LIS3_LSB_PER_GAUSS - mag_offset[1]) * mag_scale[1];
  data.z = ((float)z_ * 100 / LIS3_LSB_PER_GAUSS - mag_offset[2]) * mag_scale[2];

  UART_PRINTF("[MAG::ReadMag]: X:%.3f, Y:%.3f, Z:%.3f\r\n", data.x, data.y, data.z);
}

/***************** CALIBRATION  ******************/

// void MAG::Calibrate(uint32_t duration_ms) {
//   float vmin[3] = {1e9f, 1e9f, 1e9f};
//   float vmax[3] = {-1e9f, -1e9f, -1e9f};
//   float bx[CAL_MAX], by[CAL_MAX], bz[CAL_MAX];
//   // read uncalibrated during collection
//   for (int i = 0; i < 3; i++) {
//     mag_offset[i] = 0.0f;
//     mag_scale[i] = 1.0f;
//   }

//   // Silently collect the values

//   uint32_t n = 0;
//   const uint32_t samples = duration_ms / 20;

//   for (int i = 0; i < samples && n < CAL_MAX; i++) {
//     UART_PRINTF("[MAG] Calibrating %lu ms: rotate board through ALL orientations...\r\n",
//                 (unsigned long)duration_ms);
//     uint8_t rx[8];
//     if (NewData(rx)) {  // only keep real samples
//       int16_t x_ = (int16_t)(rx[3] << 8 | rx[2]);
//       int16_t y_ = (int16_t)(rx[5] << 8 | rx[4]);
//       int16_t z_ = (int16_t)(rx[7] << 8 | rx[6]);
//       bx[n] = (float)x_ * 100 / LIS3_LSB_PER_GAUSS;
//       by[n] = (float)y_ * 100 / LIS3_LSB_PER_GAUSS;
//       bz[n] = (float)z_ * 100 / LIS3_LSB_PER_GAUSS;
//       n++;
//     }
//     if ((k % 100) == 0) UART_PRINTF("[MAG] %lu\r\n", (unsigned long)n);
//     osDelay(20);
//   }
//   UART_PRINTF("[MAG] collected %lu samples\r\n", (unsigned long)n);

//   // --- outlier gate: raw |B| should cluster; drop samples >2.5 sigma out ---
//   double mean = 0;
//   for (uint32_t j = 0; j < n; j++) mean += sqrt(bx[j] * bx[j] + by[j] * by[j] + bz[j] * bz[j]);
//   mean /= n;
//   double var = 0;
//   for (uint32_t j = 0; j < n; j++) {
//     double m = sqrt(bx[j] * bx[j] + by[j] * by[j] + bz[j] * bz[j]) - mean;
//     var += m * m;
//   }
//   double sd = sqrt(var / n), lo = mean - 2.5 * sd, hi = mean + 2.5 * sd;

//   const uint32_t samples = duration_ms / 20;  //  6000 / 20
//   for (uint32_t k = 0; k < samples; k++) {
//     // UART_PRINTF("[MAG::Calibrate]: Collecting Samples\r\n");
//     ReadMag();  // prints each reading; harmless, just noisy
//     float v[3] = {data.x, data.y, data.z};
//     float magnitude = std::sqrt(data.x * data.x + data.y * data.y + data.z * data.z);
//     UART_PRINTF("[Mag::Calibrate]: Magnitude: %.3f\r\n", magnitude);
//     for (int i = 0; i < 3; i++) {
//       if (v[i] < vmin[i]) vmin[i] = v[i];
//       if (v[i] > vmax[i]) vmax[i] = v[i];
//     }
//     osDelay(20);
//   }

//     // RANGE
//     float range[3], avg = 0.0f;
//     for (int i = 0; i < 3; i++) {
//       mag_offset[i] = (vmax[i] + vmin[i]) * 0.5f;
//       range[i] = (vmax[i] - vmin[i]) * 0.5f;
//       avg += range[i];
//     }
//     avg /= 3.0f;

//     // SCALE
//     for (int i = 0; i < 3; i++) mag_scale[i] = (range[i] > 1e-6f) ? (avg / range[i]) : 1.0f;

//     UART_PRINTF("[MAG] offset: %.3f %.3f %.3f\r\n", mag_offset[0], mag_offset[1],
//     mag_offset[2]); UART_PRINTF("[MAG] scale : %.3f %.3f %.3f\r\n", mag_scale[0], mag_scale[1],
//     mag_scale[2]);
//   }

void MAG::Calibrate(uint32_t duration_ms) {
  static float bx[CAL_MAX], by[CAL_MAX], bz[CAL_MAX];

  for (int i = 0; i < 3; i++) {
    mag_offset[i] = 0.0f;
    mag_scale[i] = 1.0f;
  }  // raw during collect

  UART_PRINTF("[MAG] Calibrating: rotate through ALL orientations...\r\n");

  // --- collect (silent) ---
  uint32_t n = 0;
  const uint32_t samples = duration_ms / 20;
  for (uint32_t k = 0; k < samples && n < CAL_MAX; k++) {
    uint8_t rx[8];
    if (NewData(rx)) {  // only keep real samples
      int16_t x_ = (int16_t)(rx[3] << 8 | rx[2]);
      int16_t y_ = (int16_t)(rx[5] << 8 | rx[4]);
      int16_t z_ = (int16_t)(rx[7] << 8 | rx[6]);
      bx[n] = (float)x_ * 100 / LIS3_LSB_PER_GAUSS;
      by[n] = (float)y_ * 100 / LIS3_LSB_PER_GAUSS;
      bz[n] = (float)z_ * 100 / LIS3_LSB_PER_GAUSS;
      n++;
    }
    if ((k % 100) == 0) UART_PRINTF("[MAG] %lu\r\n", (unsigned long)n);
    osDelay(20);
  }
  UART_PRINTF("[MAG] collected %lu samples\r\n", (unsigned long)n);

  // --- outlier gate: raw |B| should cluster; drop samples >2.5 sigma out ---
  double mean = 0;
  for (uint32_t j = 0; j < n; j++) mean += sqrt(bx[j] * bx[j] + by[j] * by[j] + bz[j] * bz[j]);
  mean /= n;
  double var = 0;
  for (uint32_t j = 0; j < n; j++) {
    double m = sqrt(bx[j] * bx[j] + by[j] * by[j] + bz[j] * bz[j]) - mean;
    var += m * m;
  }
  double sd = sqrt(var / n), lo = mean - 2.5 * sd, hi = mean + 2.5 * sd;

  // --- min/max over inliers only ---
  float vmin[3] = {1e9f, 1e9f, 1e9f}, vmax[3] = {-1e9f, -1e9f, -1e9f};
  uint32_t used = 0;
  for (uint32_t j = 0; j < n; j++) {
    double m = sqrt(bx[j] * bx[j] + by[j] * by[j] + bz[j] * bz[j]);
    if (m < lo || m > hi) continue;  // skip the spike(s)
    float v[3] = {bx[j], by[j], bz[j]};
    for (int i = 0; i < 3; i++) {
      if (v[i] < vmin[i]) vmin[i] = v[i];
      if (v[i] > vmax[i]) vmax[i] = v[i];
    }
    used++;
  }
  UART_PRINTF("[MAG] using %lu inliers (%lu rejected)\r\n", (unsigned long)used,
              (unsigned long)(n - used));

  // --- offset / scale ---
  float range[3], avg = 0.0f;
  for (int i = 0; i < 3; i++) {
    mag_offset[i] = (vmax[i] + vmin[i]) * 0.5f;
    range[i] = (vmax[i] - vmin[i]) * 0.5f;
    if (range[i] < 1e-6f) {
      UART_PRINTF("[MAG] axis %d never moved - bad coverage\r\n", i);
      return;
    }
    avg += range[i];
  }
  avg /= 3.0f;
  for (int i = 0; i < 3; i++) mag_scale[i] = avg / range[i];

  UART_PRINTF("[MAG] offset: %.3f %.3f %.3f\r\n", mag_offset[0], mag_offset[1], mag_offset[2]);
  UART_PRINTF("[MAG] scale : %.3f %.3f %.3f\r\n", mag_scale[0], mag_scale[1], mag_scale[2]);

  // --- SELF-CHECK: corrected |B| must stay ~constant ---
  double bmin = 1e9, bmax = -1e9, bsum = 0;
  for (uint32_t j = 0; j < n; j++) {
    float cx = (bx[j] - mag_offset[0]) * mag_scale[0];
    float cy = (by[j] - mag_offset[1]) * mag_scale[1];
    float cz = (bz[j] - mag_offset[2]) * mag_scale[2];
    double m = sqrt((double)(cx * cx + cy * cy + cz * cz));
    if (m < bmin) bmin = m;
    if (m > bmax) bmax = m;
    bsum += m;
  }
  double bavg = bsum / n, spread = 100.0 * (bmax - bmin) / bavg;
  UART_PRINTF("[MAG] |B| avg=%.2f spread=%.1f%%  (<5%% good, >10%% recapture)\r\n", bavg, spread);
}