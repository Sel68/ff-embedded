#include "Peripherals.h"

DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart3_rx;
DMA_HandleTypeDef hdma_usart3_tx;
DMA_HandleTypeDef hdma_uart4_rx;
DMA_HandleTypeDef hdma_uart4_tx;
DMA_HandleTypeDef hdma_uart5_rx;
DMA_HandleTypeDef hdma_uart5_tx;
DMA_HandleTypeDef hdma_usart6_rx;
DMA_HandleTypeDef hdma_usart6_tx;
DMA_HandleTypeDef hdma_uart7_rx;
DMA_HandleTypeDef hdma_uart7_tx;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;
DMA_HandleTypeDef hdma_spi4_rx;
DMA_HandleTypeDef hdma_spi4_tx;

void DMAInit() {
  // USART1 RX
  hdma_usart1_rx.Instance = DMA2_Stream5;
  hdma_usart1_rx.Init.Request = DMA_REQUEST_USART1_RX;
  hdma_usart1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_usart1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart1_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart1_rx.Init.Mode = DMA_CIRCULAR;  // <-- circular for continuous RX
  hdma_usart1_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_usart1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_usart1_rx) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(&husart1, hdmarx, hdma_usart1_rx);

  // USART1 TX
  hdma_usart1_tx.Instance = DMA2_Stream6;
  hdma_usart1_tx.Init.Request = DMA_REQUEST_USART1_TX;
  hdma_usart1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_usart1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart1_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart1_tx.Init.Mode = DMA_NORMAL;
  hdma_usart1_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_usart1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_usart1_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&husart1, hdmatx, hdma_usart1_tx);

  HAL_NVIC_SetPriority(DMA2_Stream5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream5_IRQn);
  HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);

  // USART3 RX
  hdma_usart3_rx.Instance = DMA1_Stream1;
  hdma_usart3_rx.Init.Request = DMA_REQUEST_USART3_RX;
  hdma_usart3_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_usart3_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart3_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart3_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart3_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart3_rx.Init.Mode = DMA_CIRCULAR;  // <-- circular for continuous RX
  hdma_usart3_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_usart3_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_usart3_rx) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(&husart3, hdmarx, hdma_usart3_rx);

  // USART3 TX
  hdma_usart3_tx.Instance = DMA1_Stream2;
  hdma_usart3_tx.Init.Request = DMA_REQUEST_USART3_TX;
  hdma_usart3_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_usart3_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart3_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart3_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart3_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart3_tx.Init.Mode = DMA_NORMAL;
  hdma_usart3_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_usart3_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_usart3_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&husart3, hdmatx, hdma_usart3_tx);

  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);

  // UART4 RX
  hdma_uart4_rx.Instance = DMA2_Stream4;
  hdma_uart4_rx.Init.Request = DMA_REQUEST_UART4_RX;
  hdma_uart4_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_uart4_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_uart4_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_uart4_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_uart4_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_uart4_rx.Init.Mode = DMA_CIRCULAR;  // <-- circular for continuous RX
  hdma_uart4_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_uart4_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_uart4_rx) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(&huart4, hdmarx, hdma_uart4_rx);

  // UART4 TX
  hdma_uart4_tx.Instance = DMA1_Stream7;
  hdma_uart4_tx.Init.Request = DMA_REQUEST_UART4_TX;
  hdma_uart4_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_uart4_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_uart4_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_uart4_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_uart4_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_uart4_tx.Init.Mode = DMA_NORMAL;
  hdma_uart4_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_uart4_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_uart4_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&huart4, hdmatx, hdma_uart4_tx);

  HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);
  HAL_NVIC_SetPriority(DMA1_Stream7_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream7_IRQn);

  // UART5 RX
  __HAL_RCC_DMA1_CLK_ENABLE();
  hdma_uart5_rx.Instance = DMA1_Stream3;
  hdma_uart5_rx.Init.Request = DMA_REQUEST_UART5_RX;
  hdma_uart5_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_uart5_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_uart5_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_uart5_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_uart5_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_uart5_rx.Init.Mode = DMA_CIRCULAR;  // <-- circular for continuous RX
  hdma_uart5_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_uart5_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_uart5_rx) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(&huart5, hdmarx, hdma_uart5_rx);

  // UART5 TX
  hdma_uart5_tx.Instance = DMA1_Stream4;
  hdma_uart5_tx.Init.Request = DMA_REQUEST_UART5_TX;
  hdma_uart5_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_uart5_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_uart5_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_uart5_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_uart5_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_uart5_tx.Init.Mode = DMA_NORMAL;
  hdma_uart5_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_uart5_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_uart5_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&huart5, hdmatx, hdma_uart5_tx);

  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);

  // USART6 RX
  hdma_usart6_rx.Instance = DMA2_Stream1;
  hdma_usart6_rx.Init.Request = DMA_REQUEST_USART6_RX;  // VERY IMPORTANT (OTHERWISE DMA DOESNT
                                                        // KNOW WHICH PERIPHERAL TRIGGERS IT)
  hdma_usart6_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_usart6_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart6_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart6_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart6_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart6_rx.Init.Mode = DMA_NORMAL; /* DMA_CIRCULAR for continuous RX */
  hdma_usart6_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_usart6_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_usart6_rx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&husart6, hdmarx, hdma_usart6_rx);

  // USART6 TX
  hdma_usart6_tx.Instance = DMA2_Stream7;
  hdma_usart6_tx.Init.Request = DMA_REQUEST_USART6_TX;
  hdma_usart6_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_usart6_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart6_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart6_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart6_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart6_tx.Init.Mode = DMA_NORMAL;
  hdma_usart6_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_usart6_tx.Init.FIFOMode = DMA_FIFOMODE_ENABLE;
  hdma_usart6_tx.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
  hdma_usart6_tx.Init.MemBurst = DMA_MBURST_SINGLE;
  hdma_usart6_tx.Init.PeriphBurst = DMA_PBURST_SINGLE;

  if (HAL_DMA_Init(&hdma_usart6_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&husart6, hdmatx, hdma_usart6_tx);

  HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

  // UART7 RX
  hdma_uart7_rx.Instance = DMA1_Stream5;
  hdma_uart7_rx.Init.Request = DMA_REQUEST_UART7_RX;
  hdma_uart7_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_uart7_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_uart7_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_uart7_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_uart7_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_uart7_rx.Init.Mode = DMA_CIRCULAR;
  hdma_uart7_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_uart7_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_uart7_rx) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(&huart7, hdmarx, hdma_uart7_rx);

  // UART7 TX
  hdma_uart7_tx.Instance = DMA1_Stream6;
  hdma_uart7_tx.Init.Request = DMA_REQUEST_UART7_TX;
  hdma_uart7_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_uart7_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_uart7_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_uart7_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_uart7_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_uart7_tx.Init.Mode = DMA_NORMAL;
  hdma_uart7_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_uart7_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_uart7_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&huart7, hdmatx, hdma_uart7_tx);

  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

  // TODO: UART8 DMA (IR Board)

  // SPI1
  hdma_spi1_rx.Instance = DMA1_Stream0;
  hdma_spi1_rx.Init.Request = DMA_REQUEST_SPI1_RX;
  hdma_spi1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_spi1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_spi1_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_spi1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_spi1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_spi1_rx.Init.Mode = DMA_NORMAL;
  hdma_spi1_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_spi1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_spi1_rx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&hspi1, hdmarx, hdma_spi1_rx);

  // TX DMA: Memory → Periph  (DMA2_Stream0 — the only remaining free stream)
  hdma_spi1_tx.Instance = DMA2_Stream0;
  hdma_spi1_tx.Init.Request = DMA_REQUEST_SPI1_TX;
  hdma_spi1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_spi1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_spi1_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_spi1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_spi1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_spi1_tx.Init.Mode = DMA_NORMAL;
  hdma_spi1_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_spi1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_spi1_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&hspi1, hdmatx, hdma_spi1_tx);

  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

  // SPI4 RX
  hdma_spi4_rx.Instance = DMA2_Stream2;
  hdma_spi4_rx.Init.Request = DMA_REQUEST_SPI4_RX;
  hdma_spi4_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_spi4_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_spi4_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_spi4_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_spi4_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_spi4_rx.Init.Mode = DMA_NORMAL;
  hdma_spi4_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_spi4_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_spi4_rx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&hspi4, hdmarx, hdma_spi4_rx);

  // SPI4 TX
  hdma_spi4_tx.Instance = DMA2_Stream3;
  hdma_spi4_tx.Init.Request = DMA_REQUEST_SPI4_TX;
  hdma_spi4_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_spi4_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_spi4_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_spi4_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_spi4_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_spi4_tx.Init.Mode = DMA_NORMAL;
  hdma_spi4_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_spi4_tx.Init.FIFOMode = DMA_FIFOMODE_ENABLE;
  hdma_spi4_tx.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
  hdma_spi4_tx.Init.MemBurst = DMA_MBURST_SINGLE;
  hdma_spi4_tx.Init.PeriphBurst = DMA_PBURST_SINGLE;
  if (HAL_DMA_Init(&hdma_spi4_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&hspi4, hdmatx, hdma_spi4_tx);

  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
}