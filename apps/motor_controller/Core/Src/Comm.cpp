

uint8_t rx_buf[64];
HAL_UART_Receive_DMA(&huart1, rx_buf, sizeof(rx_buf));