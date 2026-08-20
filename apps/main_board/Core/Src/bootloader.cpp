#include "bootloader.h"

#include "TaskManager.h"

/*
 * Drain any bytes already sitting in the RX path so a stale byte isn't mistaken
 * for the reply to the 0x7F we are about to send. A 0 ms timeout makes each
 * read non-blocking: HAL returns the byte if one is ready, else HAL_TIMEOUT at
 * once. Afterwards clear any error flags the drain may have surfaced
 * (ORE/FE/NE/PE).
 */
static void BL_flush_rx(UART_HandleTypeDef* uart) {
  uint8_t junk;
  while (HAL_UART_Receive(uart, &junk, 1, 0) == HAL_OK);
  __HAL_UART_CLEAR_OREFLAG(uart);  // then clear flags
  __HAL_UART_CLEAR_FEFLAG(uart);
  __HAL_UART_CLEAR_NEFLAG(uart);
  __HAL_UART_CLEAR_PEFLAG(uart);  // PE clears properly because RDR already read
}

static BL_RV BL_init(UART_HandleTypeDef* uart, uint8_t reset_pin, uint8_t boot_pin) {
  for (int i = 0; i < 5; i++) {
    tca9539_enter_bootloader(reset_pin, boot_pin);
    osDelay(pdMS_TO_TICKS(100));  // After BOOT0 assert before sending 0x7F, bootloader needs
                                  // time to loadup
    //   // put the mcu in the boot mode
    //   HAL_GPIO_WritePin(GPIOA, BOOT0, GPIO_PIN_SET);

    //   // Now, the boot mode is sampled at the RESET (as per datasheet of the
    //   // stm32f031), thus, we must reset our PC as well.

    //   osDelay(10);

    //   // Pulse NRST
    //   HAL_GPIO_WritePin(NRST_Port, NRST_Pin, GPIO_PIN_RESET);
    //   osDelay(10);
    //   HAL_GPIO_WritePin(NRST_Port, NRST_Pin, GPIO_PIN_SET);

    //   // Wait for the MCU to load up
    //   osDelay(50);

    // flushing the receiver
    BL_flush_rx(uart);

    // Since we put the stm32f031 in boot mode, it checks its RX.
    // Sending the 0x7F frame to initiate the bootloader sequence.

    uint8_t frameBit = 0x7F;
    HAL_UART_Transmit(uart, &frameBit, sizeof(frameBit), BL_UART_TIMEOUT_MS);

    osDelay(pdMS_TO_TICKS(100));  // give BL time to respond

    // Wait for ACK signal which is also 0x7F
    uint8_t ack_resp = 0xAA;  // sentinel: If this returns; nothing comes back
    HAL_StatusTypeDef status =
        HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), BL_UART_TIMEOUT_MS);

    if (status != HAL_OK) {
      // UART error or timeout
      return BL_ERR;
    }

    if (ack_resp == BL_ACK) {
      break;
    }

    if (ack_resp != BL_ACK) {
      // Got a response but it wasn't ACK
      BL_flush_rx(uart);
      // return BL_ERR;
    }
  }
  return BL_OKAY;
}

/*--------- COMMANDS --------
For each commands, we send the command and its complement as well.
This is safety rule defined in the protocol.
*/
static BL_RV BL_GetCommand(UART_HandleTypeDef* uart, uint8_t* erase_cmd) {
  // We send the command to check if the target MCU is active and confirm which
  // type of write command is supported.

  uint8_t cmd[2];
  cmd[0] = 0x00;
  cmd[1] = 0xFF;

  HAL_UART_Transmit(uart, cmd, 2, BL_UART_TIMEOUT_MS);

  uint8_t ack_resp;
  HAL_StatusTypeDef status =
      HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), BL_UART_TIMEOUT_MS);

  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }
  if (ack_resp != BL_ACK) {
    // Got a response but it wasn't ACK
    BL_flush_rx(uart);
    return BL_ERR;
  }

  // Now, we receive three things,
  // 1. the number of bytes to follow - 1.
  // 2. protocol version.
  // 3. supported commands.
  uint8_t numBytes, protocol_version;
  status = HAL_UART_Receive(uart, &numBytes, sizeof(numBytes), BL_UART_TIMEOUT_MS);
  numBytes += 1;  // +1 because we got no of bytes to follow - 1

  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }

  status = HAL_UART_Receive(uart, &protocol_version, sizeof(protocol_version), BL_UART_TIMEOUT_MS);

  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }

  uint8_t supported_commands[numBytes];
  status = HAL_UART_Receive(uart, supported_commands, numBytes - 1, BL_UART_TIMEOUT_MS);

  status = HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), BL_UART_TIMEOUT_MS);

  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }
  if (ack_resp != BL_ACK) {
    // Got a response but it wasn't ACK
    BL_flush_rx(uart);
    return BL_ERR;
  }

  for (uint8_t i = 0; i < numBytes; i++) {
    if (supported_commands[i] == 0x43 || supported_commands[i] == 0x44) {
      *erase_cmd = supported_commands[i];
      return BL_OKAY;
    }
  }
  return BL_ERR;  // write command not found
}

// stm32 f103 supports erase only (no extended erase).

// This command allows the host to erase flash memory pages. When the bootloader
// receives the command, it transmits the ACK byte to the host. After the
// transmission of the ACK byte, the bootloader receives one byte (number of
// pages to be erased - 1), the flash memory page codes, and a checksum byte

// Note that, 255 is reserved for global erase requests.

static BL_RV BL_erase(UART_HandleTypeDef* uart) {
  uint8_t cmd[2];
  cmd[0] = 0x43;
  cmd[1] = 0xBC;

  HAL_UART_Transmit(uart, cmd, 2, BL_UART_TIMEOUT_MS);

  uint8_t ack_resp;
  HAL_StatusTypeDef status =
      HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), BL_UART_TIMEOUT_MS);

  // ADD THIS
  uart_printf("Erase cmd ACK: status=%d ack=0x%02X\r\n", (int)status, ack_resp);

  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }
  if (ack_resp != BL_ACK) {
    BL_flush_rx(uart);
    // Got a response but it wasn't ACK
    return BL_ERR;
  }

  // Now, we are supposed to erase the flash memory.
  // The flash memory of STM32F031K6T6 is mapped from 0x0800 0000 -> 0x0800 7FFF
  // We can simply erase the entire memory and it would clear the whole flash
  // region.
  uint8_t erase_cmd[2];
  erase_cmd[0] = 0xFF;  // to indicate removing the entire memory
  erase_cmd[1] = 0x00;  // complement of the above

  status = HAL_UART_Transmit(uart, erase_cmd, 2, BL_UART_TIMEOUT_MS);

  status = HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), 5000);

  // ADD THIS
  uart_printf("Erase done ACK: status=%d ack=0x%02X\r\n", (int)status, ack_resp);
  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }
  if (ack_resp != BL_ACK) {
    // Got a response but it wasn't ACK
    BL_flush_rx(uart);
    return BL_ERR;
  }

  // Erasing done.
  return BL_OKAY;
}

static BL_RV BL_write_cmd(UART_HandleTypeDef* uart, uint32_t address, uint8_t* data,
                          uint8_t numBytes) {
  uint8_t cmd[2];
  cmd[0] = 0x31;
  cmd[1] = 0xCE;

  // Send Command
  HAL_UART_Transmit(uart, cmd, 2, BL_UART_TIMEOUT_MS);

  uint8_t ack_resp;
  HAL_StatusTypeDef status =
      HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), BL_UART_TIMEOUT_MS);

  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }
  if (ack_resp != BL_ACK) {
    BL_flush_rx(uart);
    // Got a response but it wasn't ACK
    return BL_ERR;
  }

  // Send the address from where we want to start the write.
  //   uint8_t starting_addr_write[4] = {0x08, 0x00, 0x00, 0x00};
  // Calculate checksum: XOR of all bytes of the address

  // ARM is little endian
  uint8_t addr_buf[4];
  addr_buf[0] = address >> 24 & 0xFF;  // 0x08
  addr_buf[1] = address >> 16 & 0xFF;  // 0x00
  addr_buf[2] = address >> 8 & 0xFF;   // 0x00
  addr_buf[3] = address >> 0 & 0xFF;   // 0x00
  uint8_t checksum = addr_buf[0] ^ addr_buf[1] ^ addr_buf[2] ^ addr_buf[3];

  HAL_UART_Transmit(uart, addr_buf, 4, BL_UART_TIMEOUT_MS);
  HAL_UART_Transmit(uart, &checksum, 1, BL_UART_TIMEOUT_MS);

  status = HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), 5000);
  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }
  if (ack_resp != BL_ACK) {
    BL_flush_rx(uart);
    // Got a response but it wasn't ACK
    return BL_ERR;
  }

  // Send number of bytes to be written in chunks of
  // num of bytes to be written (1 byte), the data (N+1) bytes and the checksum
  // The checksum is the XOR of N and All the data bytes.

  // Calculating XOR
  uint8_t data_checksum = numBytes;

  // casting becasue numBytes = 255 ===> 255 + 1 wraps to 0 for uint8_t
  uint16_t count = (uint16_t)numBytes + 1;  // cast numBytes first, THEN add

  for (uint16_t i = 0; i < count; i++) {
    data_checksum ^= data[i];
  }

  // send N
  HAL_UART_Transmit(uart, &numBytes, sizeof(numBytes), BL_UART_TIMEOUT_MS);
  // send N + 1 bytes
  HAL_UART_Transmit(uart, data, numBytes + 1, 5000);
  // send checksum
  HAL_UART_Transmit(uart, &data_checksum, sizeof(data_checksum), BL_UART_TIMEOUT_MS);

  status = HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), BL_UART_TIMEOUT_MS);

  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }
  if (ack_resp != BL_ACK) {
    BL_flush_rx(uart);
    // Got a response but it wasn't ACK
    return BL_ERR;
  }

  return BL_OKAY;
}

static BL_RV BL_write_unprotect(UART_HandleTypeDef* uart) {
  uint8_t cmd[2] = {0x73, 0x8C};
  HAL_UART_Transmit(uart, cmd, 2, BL_UART_TIMEOUT_MS);

  uint8_t ack;
  HAL_StatusTypeDef status = HAL_UART_Receive(uart, &ack, 1, BL_UART_TIMEOUT_MS);
  if (status != HAL_OK || ack != BL_ACK) return BL_ERR;

  // Chip erases option bytes and resets itself — wait for second ACK
  status = HAL_UART_Receive(uart, &ack, 1, 10000);
  if (status != HAL_OK || ack != BL_ACK) return BL_ERR;

  return BL_OKAY;
}

BL_RV BL_extended_erase(UART_HandleTypeDef* uart) {
  uint8_t cmd[2];
  cmd[0] = 0x44;
  cmd[1] = 0xBB;

  // Send Command
  HAL_UART_Transmit(uart, cmd, 2, BL_UART_TIMEOUT_MS);

  // Wait for ACK or NACK
  uint8_t ack_resp;
  HAL_StatusTypeDef status =
      HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), BL_UART_TIMEOUT_MS);

  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }
  if (ack_resp != BL_ACK) {
    BL_flush_rx(uart);
    // Got a response but it wasn't ACK
    return BL_ERR;
  }

  uint8_t erase_cmd[3] = {0xFF, 0xFF, 0xFF ^ 0xFF};  // Mass erase + checksum

  HAL_UART_Transmit(uart, erase_cmd, 3, BL_UART_TIMEOUT_MS);

  // Wait for ACK or NACK
  status = HAL_UART_Receive(uart, &ack_resp, sizeof(ack_resp), 10000);

  if (status != HAL_OK) {
    // UART error or timeout
    return BL_ERR;
  }
  if (ack_resp != BL_ACK) {
    BL_flush_rx(uart);
    // Got a response but it wasn't ACK
    return BL_ERR;
  }

  return BL_OKAY;
}

BL_RV BL_burn_firmware(UART_HandleTypeDef* uart, uint8_t reset_pin, uint8_t boot_pin,
                       uint8_t* image, uint32_t* image_len) {
  uint8_t attempts = 3;
  BL_RV rv = BL_OKAY;

  rv = BL_init(uart, reset_pin, boot_pin);

  if (rv != BL_OKAY) {
    uart_print("Pre-WRP init failed!\r\n");
    return BL_ERR;
  }

  rv = BL_write_unprotect(uart);

  if (rv == BL_OKAY) {
    uart_print("WRP disabled, chip reset. Re-entering bootloader...\r\n");
    rv = BL_init(uart, reset_pin, boot_pin);  // must re-init after chip resets

    uart_print("After WRP disabled, BL_Init\r\n");
    if (rv != BL_OKAY) {
      uart_print("Post-WRP init failed!\r\n");
      return BL_ERR;
    }
  } else {
    uart_print("WRP already clear or unprotect failed, continuing...\r\n");
  }

  while (attempts > 0) {
    rv = BL_init(uart, reset_pin, boot_pin);
    if (rv != BL_OKAY) {
      attempts--;
      uart_print("The BL firmware init failed!!\r\n");
      continue;
    }

    // ADD THIS before BL_erase()
    uint8_t erase_cmd_byte = 0;
    rv = BL_GetCommand(uart, &erase_cmd_byte);
    if (rv != BL_OKAY) {
      uart_print("GetCommand NACK — RDP likely active!\r\n");
    }

    if (erase_cmd_byte == 0x43) {
      rv = BL_erase(uart);
    } else if (erase_cmd_byte == 0x44) {
      rv = BL_extended_erase(uart);
    }

    if (rv != BL_OKAY) {
      attempts--;
      uart_print("Couldn't use the erase command!!\r\n");
      continue;
    }

    // We start from the address 0x0800 0000
    uint32_t address = 0x08000000;
    uint32_t remaining = *image_len;
    uint8_t* data = image;

    while (remaining > 0) {
      uint16_t chunk = (remaining >= 256) ? 256 : (uint16_t)remaining;
      uint8_t N = (uint8_t)(chunk - 1);

      rv = BL_write_cmd(uart, address, data, N);

      if (rv != BL_OKAY) {
        uart_print("couldn't write!!\r\n");
        break;
      }

      address += chunk;
      data += chunk;
      remaining -= chunk;
    }
    if (rv == BL_OKAY) {
      // BOOT0 LOW + NRST pulse → run app
      tca9539_run(reset_pin, boot_pin);
      UART_PRINTF("out\r\n");
      osDelay(1);
      return BL_OKAY;
    }
    attempts--;
  }

  return BL_ERR;  // attempts exhausted
}
