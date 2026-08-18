#include "usart.h"

UART_HandleTypeDef husart1;
UART_HandleTypeDef husart2;
UART_HandleTypeDef husart3;
UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;
UART_HandleTypeDef husart6;
UART_HandleTypeDef huart7;
UART_HandleTypeDef huart8;

void UartInit() {
  Usart1Init(115200);
  Usart2Init();
  Usart3Init(115200);
  Uart4Init(115200);
  Uart5Init(115200);
  Usart6Init();
  Uart7Init(115200);
  Uart8Init();
}

void Usart1Init(uint32_t baudrate) {
  husart1.Instance = USART1;
  husart1.Init.BaudRate = baudrate;
  if (baudrate == 115200) {
    husart1.Init.WordLength = UART_WORDLENGTH_9B;
    husart1.Init.Parity = UART_PARITY_EVEN;
  } else {
    husart1.Init.WordLength = UART_WORDLENGTH_8B;
    husart1.Init.Parity = UART_PARITY_NONE;
  }
  husart1.Init.StopBits = UART_STOPBITS_1;
  husart1.Init.Mode = UART_MODE_TX_RX;
  husart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  husart1.Init.OverSampling = UART_OVERSAMPLING_16;
  husart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  husart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  husart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&husart1) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&husart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&husart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&husart1) != HAL_OK) {
    Error_Handler();
  }
  HAL_NVIC_DisableIRQ(USART1_IRQn);
}

void Usart2Init(void) {
  husart2.Instance = USART2;
  husart2.Init.BaudRate = 115200;
  husart2.Init.WordLength = UART_WORDLENGTH_8B;
  husart2.Init.StopBits = UART_STOPBITS_1;
  husart2.Init.Parity = UART_PARITY_NONE;
  husart2.Init.Mode = UART_MODE_TX_RX;
  husart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  husart2.Init.OverSampling = UART_OVERSAMPLING_16;
  husart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  husart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  husart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&husart2) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&husart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&husart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void Usart3Init(uint32_t baudrate) {
  husart3.Instance = USART3;
  husart3.Init.BaudRate = baudrate;
  if (baudrate == 115200) {
    husart3.Init.WordLength = UART_WORDLENGTH_9B;
    husart3.Init.Parity = UART_PARITY_EVEN;
  } else {
    husart3.Init.WordLength = UART_WORDLENGTH_8B;
    husart3.Init.Parity = UART_PARITY_NONE;
  }
  husart3.Init.StopBits = UART_STOPBITS_1;
  husart3.Init.Mode = UART_MODE_TX_RX;
  husart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  husart3.Init.OverSampling = UART_OVERSAMPLING_16;
  husart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  husart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  husart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&husart3) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&husart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&husart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&husart3) != HAL_OK) {
    Error_Handler();
  }
  HAL_NVIC_DisableIRQ(USART3_IRQn);
}

void Uart4Init(uint32_t baudrate) {
  huart4.Instance = UART4;
  huart4.Init.BaudRate = baudrate;
  if (baudrate == 115200) {
    huart4.Init.WordLength = UART_WORDLENGTH_9B;
    huart4.Init.Parity = UART_PARITY_EVEN;
  } else {
    huart4.Init.WordLength = UART_WORDLENGTH_8B;
    huart4.Init.Parity = UART_PARITY_NONE;
  }
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart4) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  HAL_NVIC_DisableIRQ(UART4_IRQn);
}

void Uart5Init(uint32_t baudrate) {
  huart5.Instance = UART5;
  huart5.Init.BaudRate = baudrate;
  if (baudrate == 115200) {
    huart5.Init.WordLength = UART_WORDLENGTH_9B;
    huart5.Init.Parity = UART_PARITY_EVEN;
  } else {
    huart5.Init.WordLength = UART_WORDLENGTH_8B;
    huart5.Init.Parity = UART_PARITY_NONE;
  }
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  huart5.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart5.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart5.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart5) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart5, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart5, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart5) != HAL_OK) {
    Error_Handler();
  }
  HAL_NVIC_DisableIRQ(UART5_IRQn);
}

void Usart6Init(void) {
  husart6.Instance = USART6;
  husart6.Init.BaudRate = 2000000;
  husart6.Init.WordLength = UART_WORDLENGTH_8B;
  husart6.Init.StopBits = UART_STOPBITS_1;
  husart6.Init.Parity = UART_PARITY_NONE;
  husart6.Init.Mode = UART_MODE_TX_RX;
  husart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  husart6.Init.OverSampling = UART_OVERSAMPLING_16;
  husart6.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  husart6.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  husart6.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&husart6) != HAL_OK) {
    Error_Handler();
  }
  // TODO: Can FIFO mode help?
  if (HAL_UARTEx_SetTxFifoThreshold(&husart6, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&husart6, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&husart6) != HAL_OK) {
    Error_Handler();
  }
  HAL_NVIC_SetPriority(USART6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART6_IRQn);
}

void Uart7Init(uint32_t baudrate) {
  huart7.Instance = UART7;
  huart7.Init.BaudRate = baudrate;
  if (baudrate == 115200) {
    huart7.Init.WordLength = UART_WORDLENGTH_9B;
    huart7.Init.Parity = UART_PARITY_EVEN;
  } else {
    huart7.Init.WordLength = UART_WORDLENGTH_8B;
    huart7.Init.Parity = UART_PARITY_NONE;
  }
  huart7.Init.StopBits = UART_STOPBITS_1;
  huart7.Init.Mode = UART_MODE_TX_RX;
  huart7.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart7.Init.OverSampling = UART_OVERSAMPLING_16;
  huart7.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart7.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart7.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart7) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart7, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart7, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart7) != HAL_OK) {
    Error_Handler();
  }
  HAL_NVIC_DisableIRQ(UART7_IRQn);
}

void Uart8Init(void) {
  huart8.Instance = UART8;
  huart8.Init.BaudRate = 115200;
  huart8.Init.WordLength = UART_WORDLENGTH_9B;
  huart8.Init.StopBits = UART_STOPBITS_1;
  huart8.Init.Parity = UART_PARITY_EVEN;
  huart8.Init.Mode = UART_MODE_TX_RX;
  huart8.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart8.Init.OverSampling = UART_OVERSAMPLING_16;
  huart8.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart8.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart8.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart8, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart8, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart8) != HAL_OK) {
    Error_Handler();
  }
  HAL_NVIC_SetPriority(UART8_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(UART8_IRQn);
}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle) {
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  if (uartHandle->Instance == USART1) {
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    PeriphClkInitStruct.Usart16ClockSelection = RCC_USART16CLKSOURCE_D2PCLK2;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
      Error_Handler();
    }
  } else if (uartHandle->Instance == USART2) {
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USART2;
    PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
      Error_Handler();
    }
  } else if (uartHandle->Instance == USART3) {
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USART3;
    PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
      Error_Handler();
    }
  } else if (uartHandle->Instance == UART4) {
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_UART4;
    PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
      Error_Handler();
    }
  } else if (uartHandle->Instance == UART5) {
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_UART5;
    PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
      Error_Handler();
    }
  } else if (uartHandle->Instance == USART6) {
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USART6;
    PeriphClkInitStruct.Usart16ClockSelection = RCC_USART16CLKSOURCE_D2PCLK2;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
      Error_Handler();
    }
  } else if (uartHandle->Instance == UART7) {
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_UART7;
    PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
      Error_Handler();
    }
  } else if (uartHandle->Instance == UART8) {
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_UART8;
    PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
      Error_Handler();
    }
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle) {
  if (uartHandle->Instance == USART1) {
    __HAL_RCC_USART1_CLK_DISABLE();
    HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_DMA_DeInit(uartHandle->hdmatx);
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9 | GPIO_PIN_10);
  } else if (uartHandle->Instance == USART2) {
    __HAL_RCC_USART2_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2 | GPIO_PIN_3);
  } else if (uartHandle->Instance == USART3) {
    __HAL_RCC_USART3_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_10 | GPIO_PIN_11);
    HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_DMA_DeInit(uartHandle->hdmatx);
  } else if (uartHandle->Instance == UART4) {
    __HAL_RCC_UART4_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_0 | GPIO_PIN_1);
    HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_DMA_DeInit(uartHandle->hdmatx);
  } else if (uartHandle->Instance == UART5) {
    __HAL_RCC_UART5_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_5 | GPIO_PIN_6);
    HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_DMA_DeInit(uartHandle->hdmatx);
  } else if (uartHandle->Instance == USART6) {
    __HAL_RCC_USART6_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOG, GPIO_PIN_9 | GPIO_PIN_14);
    HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_DMA_DeInit(uartHandle->hdmatx);
    HAL_NVIC_DisableIRQ(USART6_IRQn);
  } else if (uartHandle->Instance == UART7) {
    __HAL_RCC_UART7_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOF, GPIO_PIN_6 | GPIO_PIN_7);
    HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_DMA_DeInit(uartHandle->hdmatx);
  } else if (uartHandle->Instance == UART8) {
    __HAL_RCC_UART8_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOE, GPIO_PIN_0 | GPIO_PIN_1);
    HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_DMA_DeInit(uartHandle->hdmatx);
    HAL_NVIC_DisableIRQ(UART8_IRQn);
  }
}