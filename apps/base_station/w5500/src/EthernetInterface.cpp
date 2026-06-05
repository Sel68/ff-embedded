#include "EthernetInterface.h"
// #include "NetworkConfig.h"

#define UDP_GATEWAY_BASE_IP_0 192
#define UDP_GATEWAY_BASE_IP_1 168
#define UDP_GATEWAY_BASE_IP_2 1
#define UDP_GATEWAY_BASE_IP_3 102

#include <stdio.h>
#include <string.h>

wiz_NetInfo net_info = {.mac = {0x00, 0x08, 0xDC, 0x12, 0xf0, 0xf0},
                        .ip = {UDP_GATEWAY_BASE_IP_0, UDP_GATEWAY_BASE_IP_1, UDP_GATEWAY_BASE_IP_2,
                               UDP_GATEWAY_BASE_IP_3},  // This device's IP address
                        .sn = {255, 255, 255, 0},
                        .gw = {0, 0, 0, 0},
                        .dns = {8, 8, 8, 8},
                        .dhcp = NETINFO_STATIC};

// EXTERNAL
uint8_t debug_enabled = 1;
uint8_t gateway_id = 0;

// **Select W5500 for SPI Communication**
// Enhanced chip select function with debugging
void cs_select() {
  // UART_PRINT("W5500: CS pin -> LOW (selecting chip)\r\n");

  // Check if the pin is defined correctly
  if (W5500_CS_Pin == 0) {
    // UART_PRINT("ERROR: W5500_CS_Pin not defined properly!\r\n");
  }

  // EXTERNAL
  HAL_GPIO_WritePin(GPIOA, W5500_CS_Pin, GPIO_PIN_RESET);

  // Verify the pin state
  // EXTERNAL
  if (HAL_GPIO_ReadPin(GPIOA, W5500_CS_Pin) != GPIO_PIN_RESET) {
    // UART_PRINT("ERROR: CS pin did not go LOW!\r\n");
  }

  for (volatile int i = 0; i < 20; i++);  // Small delay
}

// **Deselect W5500 (End SPI Communication)**
void cs_deselect() {
  for (volatile int i = 0; i < 20; i++);  // Small delay

  // UART_PRINT("W5500: CS pin -> HIGH (deselecting chip)\r\n");
  HAL_GPIO_WritePin(GPIOA, W5500_CS_Pin, GPIO_PIN_SET);

  // Verify the pin state
  if (HAL_GPIO_ReadPin(GPIOA, W5500_CS_Pin) != GPIO_PIN_SET) {
    // UART_PRINT("ERROR: CS pin did not go HIGH!\r\n");
  }

  for (volatile int i = 0; i < 20; i++);  // Small delay
}

uint8_t SPIReadWrite(uint8_t data) {
  uint32_t timeout;

  // Log the data being sent
  if (debug_enabled) {
    UART_PRINTF("SPI_TX: Sending 0x%02X\r\n", data);
  }

  // Wait for TXE with timeout
  if (debug_enabled) UART_PRINT("SPI: Waiting for TXE flag...\r\n");
  // EXTERNAL
  timeout = HAL_GetTick() + 200;  // 200ms timeout
  while ((hspi1.Instance->SR & SPI_FLAG_TXE) != SPI_FLAG_TXE) {
    if (HAL_GetTick() > timeout) {
      if (debug_enabled) {
        // UART_PRINTF( "SPI ERROR: TXE timeout!\r\n");
        //
        UART_PRINTF("SPI2->SR = 0x%08lX\r\n", hspi1.Instance->SR);

        if (!(hspi1.Instance->CR1 & SPI_CR1_SPE)) {
          UART_PRINT("SPI ERROR: SPI is not enabled!\r\n");
          hspi1.Instance->CR1 |= SPI_CR1_SPE;
          UART_PRINT("SPI: Attempted to re-enable SPI\r\n");
        }
      }
      return 0xFF;  // Return error value
    }
  }

  if (debug_enabled) UART_PRINT("SPI: TXE flag set, writing data\r\n");

  // Write data to SPI data register
  *(__IO uint8_t*)&hspi1.Instance->DR = data;

  // Wait for RXNE with timeout
  if (debug_enabled) UART_PRINT("SPI: Waiting for RXNE flag...\r\n");
  timeout = HAL_GetTick() + 200;  // 200ms timeout
  while ((hspi1.Instance->SR & SPI_FLAG_RXNE) != SPI_FLAG_RXNE) {
    if (HAL_GetTick() > timeout) {
      if (debug_enabled) {
        UART_PRINT("SPI ERROR: RXNE timeout!\r\n");

        UART_PRINTF("SPI2->SR = 0x%08lX\r\n", hspi1.Instance->SR);

        if (hspi1.Instance->SR & SPI_SR_BSY) {
          UART_PRINT("SPI ERROR: SPI is busy!\r\n");
        }
      }
      return 0xFF;  // Return error value
    }
  }

  if (debug_enabled) UART_PRINT("SPI: RXNE flag set, reading data\r\n");

  // Read received data
  uint8_t received = *(__IO uint8_t*)&hspi1.Instance->DR;

  // Log the received data
  if (debug_enabled) {
    UART_PRINTF("SPI_RX: Received 0x%02X\r\n", received);
  }

  return received;
}

// SPI Write Function (Single Byte)
void wizchip_write(uint8_t byte) { SPIReadWrite(byte); }

// SPI Read Function (Single Byte)
uint8_t wizchip_read(void) { return SPIReadWrite(0x00); }

void wizchip_read_burst(uint8_t* buff, uint16_t len) {
  for (int i = 0; i < len; i++) {
    buff[i] = wizchip_read();
  }
}

void wizchip_write_burst(uint8_t* data, uint16_t len) {
  for (int i = 0; i < len; i++) {
    wizchip_write(data[i]);
  }
}

/**
 *@brief Initialize the pins for the W5500 (RESET and SCS)
 */
void w5500_pins_init() {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  // Enable clock for GPIOA (or change if using a different port)
  __HAL_RCC_GPIOA_CLK_ENABLE();
  // Configure RESET and SCS as outputs
  GPIO_InitStruct.Pin = W5500_CS_Pin | W5500_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

// Enhanced W5500 reset function with debugging
void w5500_reset() {
  UART_PRINT("W5500: Starting reset sequence\r\n");

  // Check if the pin is defined correctly
  if (W5500_RST_Pin == 0) {
    UART_PRINT("ERROR: W5500_RST_Pin not defined properly!\r\n");
  }

  // Hardware reset: pull RESET low
  UART_PRINT("W5500: RST pin -> LOW\r\n");
  HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_RESET);

  // Verify the pin state
  if (HAL_GPIO_ReadPin(W5500_RST_GPIO_Port, W5500_RST_Pin) != GPIO_PIN_RESET) {
    UART_PRINT("ERROR: RST pin did not go LOW!\r\n");
  }

  // Hold reset for at least 2ms
  UART_PRINT("W5500: Holding reset for 2ms\r\n");
  HAL_Delay(10);

  // Bring RESET high to complete the reset sequence
  UART_PRINT("W5500: RST pin -> HIGH\r\n");
  HAL_GPIO_WritePin(W5500_RST_GPIO_Port, W5500_RST_Pin, GPIO_PIN_SET);

  // Verify the pin state
  if (HAL_GPIO_ReadPin(W5500_RST_GPIO_Port, W5500_RST_Pin) != GPIO_PIN_SET) {
    UART_PRINT("ERROR: RST pin did not go HIGH!\r\n");
  }

  // Wait for chip to stabilize
  UART_PRINT("W5500: Waiting 50ms for chip stabilization\r\n");
  HAL_Delay(50);

  UART_PRINT("W5500: Reset sequence completed\r\n");
}

void w5500_register_spi() {
  // Register callback functions for chip select/deselect
  reg_wizchip_cs_cbfunc(cs_select, cs_deselect);

  // Register SPI read/write callback functions
  reg_wizchip_spi_cbfunc(wizchip_read, wizchip_write);

  // Register SPI burst read/write callback functions
  reg_wizchip_spiburst_cbfunc(wizchip_read_burst, wizchip_write_burst);
}

void w5500_init() {
  // Setup the gateway IP address
  net_info.ip[3] += gateway_id;
  net_info.mac[5] += gateway_id;

  // Deselect the chip (SCS high)
  HAL_GPIO_WritePin(W5500_CS_GPIO_Port, W5500_CS_Pin, GPIO_PIN_SET);

  // Reset the w5500
  w5500_reset();

  // Register SPI callbacks
  w5500_register_spi();
  UART_PRINT("WIZCHIP registered spi \r\n");
  HAL_Delay(300);

  // Initialize the W5500 chip with the specified memory allocation per socket
  // Allocate memory for each socket (2KB per RX and TX buffer for 8 sockets)
  uint8_t memory_for_each_socket[2][8] = {
      {2, 2, 2, 2, 2, 2, 2, 2},  // Receive buffer sizes
      {2, 2, 2, 2, 2, 2, 2, 2}   // Transmit buffer sizes
  };

  if (ctlwizchip(CW_INIT_WIZCHIP, (void*)memory_for_each_socket) == -1) {
    UART_PRINT("WIZCHIP initialization failed\r\n");
    while (1);
  }

  UART_PRINT("### setting SHAR ### \r\n");
  setSHAR(net_info.mac);
  UART_PRINT("### done setting SHAR ### \r\n");

  UART_PRINT("### checking cable presence ### \r\n");
  w5500_phy_link();
  UART_PRINT("### done checking cable presence ### \r\n");

  UART_PRINT("### checking phy status ### \r\n");
  w5500_phy_status();
  UART_PRINT("### done checking phy status ### \r\n");

  UART_PRINT("### setting net info ### \r\n");
  w5500_set_netinfo();
  UART_PRINT("### done setting net info ### \r\n");
  debug_enabled = 0;
}

void RunLEDsIfCableOff() {
  // HAL_GPIO_TogglePin(D3_LED_RED_GPIO_Port, D3_LED_RED_Pin);
  // HAL_Delay(150);
  // HAL_GPIO_TogglePin(D3_LED_GREEN_GPIO_Port, D3_LED_GREEN_Pin);
  // HAL_Delay(150);
  // HAL_GPIO_TogglePin(D5_LED_GREEN_GPIO_Port, D5_LED_GREEN_Pin);
  // HAL_Delay(150);
  // HAL_GPIO_TogglePin(D5_LED_RED_GPIO_Port, D5_LED_RED_Pin);
  // HAL_Delay(150);
}

void RunLEDsIfCableOn() {
  // HAL_GPIO_WritePin(GPIOB, D3_LED_RED_Pin | D3_LED_GREEN_Pin | D5_LED_GREEN_Pin |
  // D5_LED_RED_Pin,
  //                   GPIO_PIN_SET);
}

// Tries again and again till cable is connected
void w5500_phy_link() {
  uint8_t phy_status;
  int error_status;
  do {
    // Get the PHY link status
    error_status = ctlwizchip(CW_GET_PHYLINK, (void*)&phy_status);
    if (error_status == -1) {
      UART_PRINT("Failed to get PHY link info.\r\nTrying again...\r\n");
      continue;
    }

    // Check if the cable is not connected
    if (phy_status == PHY_LINK_OFF) {
      UART_PRINT("[w5500] Cable is not connected.\r\n");
      RunLEDsIfCableOff();
    }
  } while (error_status == -1 || phy_status == PHY_LINK_OFF);
  UART_PRINT("[w5500] Cable is connected!\r\n");
  RunLEDsIfCableOn();
}

/**
 * @brief Checks and prints the PHY status and configuration.
 *
 * This function retrieves and prints the PHY link status and configuration, including mode, speed,
 * and duplex settings.
 *
 * @return void
 */
void w5500_phy_status() {
  uint8_t phy_status;
  // Get the PHY link status
  if (ctlwizchip(CW_GET_PHYLINK, (void*)&phy_status) == -1) {
    UART_PRINT("Failed to get PHY link status.\r\n");
    return;
  }

  // Print the PHY link status
  if (phy_status == PHY_LINK_ON) {
    UART_PRINT("PHY Link is ON.\r\n");
  } else {
    UART_PRINT("PHY Link is OFF.\r\n");
  }

  // Get the PHY configuration (optional, for more detailed information)
  wiz_PhyConf phy_conf;
  if (ctlwizchip(CW_GET_PHYCONF, (void*)&phy_conf) == -1) {
    UART_PRINT("Failed to get PHY configuration.\r\n");
    return;
  }

  // Print the PHY configuration
  UART_PRINT("PHY Mode: ");
  switch (phy_conf.by) {
    case PHY_CONFBY_HW:
      UART_PRINT("Configured by hardware.\r\n");
      break;
    case PHY_CONFBY_SW:
      UART_PRINT("Configured by software.\r\n");
      break;
    default:
      UART_PRINT("Unknown.\r\n");
      break;
  }

  UART_PRINT("PHY Speed: ");
  switch (phy_conf.speed) {
    case PHY_SPEED_10: {
      UART_PRINT("10 Mbps.\r\n");
      break;
    }
    case PHY_SPEED_100: {
      UART_PRINT("100 Mbps.\r\n");
      break;
    }
    default:
      UART_PRINT("Unknown.\r\n");
      break;
  }
  UART_PRINT("PHY Duplex: ");
  switch (phy_conf.duplex) {
    case PHY_DUPLEX_HALF: {
      UART_PRINT("Half duplex\r\n");
      break;
    }
    case PHY_DUPLEX_FULL:
      UART_PRINT("Full duplex.\r\n");
      break;
    default:
      UART_PRINT("Unknown.\r\n");
      break;
  }

  // Print the PHY negotiation mode
  UART_PRINT("PHY Negotiation Mode: ");
  switch (phy_conf.mode) {
    case PHY_MODE_MANUAL:
      UART_PRINT("Manual.\r\n");
      break;
    case PHY_MODE_AUTONEGO:
      UART_PRINT("Auto-negotiation.\r\n");
      break;
    default:
      UART_PRINT("Unknown.\r\n");
      break;
  }
}

void w5500_set_netinfo() {
  // Set the network configuration
  wizchip_setnetinfo(&net_info);

  // Declare variables to hold current settings
  uint8_t current_ip[4], current_gw[4], current_sn[4], current_mac[6];

  // Read back all network settings
  getSIPR(current_ip);
  getGAR(current_gw);
  getSUBR(current_sn);
  getSHAR(current_mac);

  // Verify IP address
  UART_PRINTF("Configured IP: %d.%d.%d.%d\r\n", current_ip[0], current_ip[1], current_ip[2],
              current_ip[3]);

  // Verify Gateway
  UART_PRINTF("Configured GW: %d.%d.%d.%d\r\n", current_gw[0], current_gw[1], current_gw[2],
              current_gw[3]);

  // Verify Subnet Mask
  UART_PRINTF("Configured SN: %d.%d.%d.%d\r\n", current_sn[0], current_sn[1], current_sn[2],
              current_sn[3]);

  // Verify MAC Address
  UART_PRINTF("Configured MAC: %02X:%02X:%02X:%02X:%02X:%02X\r\n", current_mac[0], current_mac[1],
              current_mac[2], current_mac[3], current_mac[4], current_mac[5]);

  // IGNORED DHCP

  // Check if configuration matches what we set
  if (memcmp(current_ip, net_info.ip, 4) != 0 || memcmp(current_gw, net_info.gw, 4) != 0 ||
      memcmp(current_sn, net_info.sn, 4) != 0 || memcmp(current_mac, net_info.mac, 6) != 0) {
    UART_PRINT("WARNING: Network configuration mismatch detected!\r\n");
    while (1);
  } else {
    UART_PRINT("Network configuration verified successfully.\r\n");
  }
}
