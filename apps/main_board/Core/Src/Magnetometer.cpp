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
  }-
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
  data.z =
      ((float)z_ * 100 / LIS3_LSB_PER_GAUSS - mag_offset[2]) * mag_scale[2];
}

// diff from ReadMag gives degree (not directional field strengths)
float MAG::GetHeading() {
  float heading = atan2f(data.y, data.x) * 180.0f / M_PI;
  if (heading < 0) {
    heading += 360.0f;
  }
  return heading;
}

void MAG::Calibrate(uint32_t duration_ms) {
#if MAG_CALIBRATE_MODE

    // ── CALIBRATION MODE: runs once, prints values to UART ───────────────
    static float bx[CAL_MAX], by[CAL_MAX], bz[CAL_MAX];

    for (int i = 0; i < 3; i++) {
        mag_offset[i] = 0.0f;
        mag_scale[i]  = 1.0f;
    }

    UART_PRINTF("[MAG] Calibrating: rotate through ALL orientations...\r\n");

    uint32_t n = 0;
    const uint32_t samples = duration_ms / 20;
    for (uint32_t k = 0; k < samples && n < CAL_MAX; k++) {
        uint8_t rx[8];
        if (NewData(rx)) {
            int16_t x_ = (int16_t)(rx[3] << 8 | rx[2]);
            int16_t y_ = (int16_t)(rx[5] << 8 | rx[4]);
            int16_t z_ = (int16_t)(rx[7] << 8 | rx[6]);
            bx[n] = (float)x_ * 100.0f / LIS3_LSB_PER_GAUSS;
            by[n] = (float)y_ * 100.0f / LIS3_LSB_PER_GAUSS;
            bz[n] = (float)z_ * 100.0f / LIS3_LSB_PER_GAUSS;
            n++;
        }
        if ((k % 100) == 0) UART_PRINTF("[MAG] samples: %lu\r\n", (unsigned long)n);
        osDelay(20);
    }
    UART_PRINTF("[MAG] collected %lu samples\r\n", (unsigned long)n);

    // Outlier gate (2.5 sigma on |B|)
    double mean = 0;
    for (uint32_t j = 0; j < n; j++)
        mean += sqrt(bx[j]*bx[j] + by[j]*by[j] + bz[j]*bz[j]);
    mean /= n;
    double var = 0;
    for (uint32_t j = 0; j < n; j++) {
        double d = sqrt(bx[j]*bx[j] + by[j]*by[j] + bz[j]*bz[j]) - mean;
        var += d * d;
    }
    double sd = sqrt(var / n);
    double lo = mean - 2.5 * sd, hi = mean + 2.5 * sd;

    float vmin[3] = { 1e9f,  1e9f,  1e9f};
    float vmax[3] = {-1e9f, -1e9f, -1e9f};
    uint32_t used = 0;
    for (uint32_t j = 0; j < n; j++) {
        double m = sqrt(bx[j]*bx[j] + by[j]*by[j] + bz[j]*bz[j]);
        if (m < lo || m > hi) continue;
        if (bx[j] < vmin[0]) vmin[0] = bx[j];
        if (bx[j] > vmax[0]) vmax[0] = bx[j];
        if (by[j] < vmin[1]) vmin[1] = by[j];
        if (by[j] > vmax[1]) vmax[1] = by[j];
        if (bz[j] < vmin[2]) vmin[2] = bz[j];
        if (bz[j] > vmax[2]) vmax[2] = bz[j];
        used++;
    }
    UART_PRINTF("[MAG] inliers: %lu / %lu\r\n", (unsigned long)used, (unsigned long)n);

    float range[3], avg = 0.0f;
    for (int i = 0; i < 3; i++) {
        mag_offset[i] = (vmax[i] + vmin[i]) * 0.5f;
        range[i]      = (vmax[i] - vmin[i]) * 0.5f;
        if (range[i] < 1e-6f) {
            UART_PRINTF("[MAG] axis %d never moved — bad coverage\r\n", i);
            return;
        }
        avg += range[i];
    }
    avg /= 3.0f;
    for (int i = 0; i < 3; i++) mag_scale[i] = avg / range[i];

    // Self-check
    double bmin = 1e9, bmax = -1e9, bsum = 0;
    for (uint32_t j = 0; j < n; j++) {
        float cx = (bx[j] - mag_offset[0]) * mag_scale[0];
        float cy = (by[j] - mag_offset[1]) * mag_scale[1];
        float cz = (bz[j] - mag_offset[2]) * mag_scale[2];
        double m = sqrt((double)(cx*cx + cy*cy + cz*cz));
        if (m < bmin) bmin = m;
        if (m > bmax) bmax = m;
        bsum += m;
    }
    double bavg   = bsum / n;
    double spread = 100.0 * (bmax - bmin) / bavg;

    // ── Print everything so you can paste directly into the header ───────
    UART_PRINTF("[MAG] |B| avg=%.2f spread=%.1f%%\r\n", bavg, spread);
    UART_PRINTF("[MAG] =============================================\r\n");
    UART_PRINTF("[MAG] Copy these into Magnetometer.h and set\r\n");
    UART_PRINTF("[MAG] MAG_CALIBRATE_MODE 0 to skip next time:\r\n");
    UART_PRINTF("[MAG] #define MAG_OFFSET_X  %.4ff\r\n", mag_offset[0]);
    UART_PRINTF("[MAG] #define MAG_OFFSET_Y  %.4ff\r\n", mag_offset[1]);
    UART_PRINTF("[MAG] #define MAG_OFFSET_Z  %.4ff\r\n", mag_offset[2]);
    UART_PRINTF("[MAG] #define MAG_SCALE_X   %.4ff\r\n", mag_scale[0]);
    UART_PRINTF("[MAG] #define MAG_SCALE_Y   %.4ff\r\n", mag_scale[1]);
    UART_PRINTF("[MAG] #define MAG_SCALE_Z   %.4ff\r\n", mag_scale[2]);
    UART_PRINTF("[MAG] =============================================\r\n");

    // Halt here so you can read the output before the main loop starts
    UART_PRINTF("[MAG] Done. Set MAG_CALIBRATE_MODE 0 and reflash.\r\n");
    while (1) { osDelay(1000); }

#else

    // ── NORMAL MODE: load saved values, skip calibration entirely ────────
    mag_offset[0] = MAG_OFFSET_X;
    mag_offset[1] = MAG_OFFSET_Y;
    mag_offset[2] = MAG_OFFSET_Z;
    mag_scale[0]  = MAG_SCALE_X;
    mag_scale[1]  = MAG_SCALE_Y;
    mag_scale[2]  = MAG_SCALE_Z;

    UART_PRINTF("[MAG] Using saved calibration:\r\n");
    UART_PRINTF("[MAG] offset: %.4f  %.4f  %.4f\r\n",
                mag_offset[0], mag_offset[1], mag_offset[2]);
    UART_PRINTF("[MAG] scale : %.4f  %.4f  %.4f\r\n",
                mag_scale[0],  mag_scale[1],  mag_scale[2]);

#endif
}