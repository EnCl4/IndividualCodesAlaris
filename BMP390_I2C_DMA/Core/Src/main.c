/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "bmp390_dma.h"
#include <stdio.h>
#include <string.h>

// Global Variables
I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c1_tx;
UART_HandleTypeDef huart2;

BMP390_DMA_HandleTypeDef bmp390;
volatile uint8_t bmp390_data_ready = 0;

// Function Prototypes
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);

// BMP390 Data Ready Callback
void BMP390_DataReady_Callback(void) {
    bmp390_data_ready = 1;

    // Calculate altitude
    BMP390_CalculateAltitude(&bmp390, 101325.0f);
}

int main(void) {
    HAL_Init();
    SystemClock_Config();

    // Initialize all configured peripherals
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_I2C1_Init();
    MX_USART2_UART_Init();

    // Initialize BMP390 with DMA
    if (BMP390_DMA_Init(&bmp390, &hi2c1, &hdma_i2c1_rx, &hdma_i2c1_tx) != HAL_OK) {
        Error_Handler();
    }

    // Set data ready callback
    BMP390_DMA_SetCallback(&bmp390, BMP390_DataReady_Callback);

    // Start auto-polling at 10Hz (100ms interval)
    BMP390_DMA_AutoPolling_Start(&bmp390, 100);

    char msg[] = "BMP390 DMA Demo Started\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);

    while (1) {
        // Process auto-polling (non-blocking)
        BMP390_DMA_AutoPolling_Process(&bmp390);

        // Check if new data is ready
        if (bmp390_data_ready) {
            bmp390_data_ready = 0;

            // Send data via UART
            char buffer[100];
            int len = snprintf(buffer, sizeof(buffer),
                              "Temp: %.2f C, Press: %.2f Pa, Alt: %.2f m\r\n",
                              bmp390.temperature,
                              bmp390.pressure,
                              bmp390.altitude);

            if (len > 0) {
                HAL_UART_Transmit(&huart2, (uint8_t*)buffer, len, HAL_MAX_DELAY);
            }
        }

        // Other tasks can run here while DMA handles I2C
        HAL_Delay(1);  // Small delay for other tasks
    }
}

// I2C1 Initialization with DMA support
void MX_I2C1_Init(void) {
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 400000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        Error_Handler();
    }
}

// DMA Initialization
void MX_DMA_Init(void) {
    // DMA controller clock enable
    __HAL_RCC_DMA1_CLK_ENABLE();

    // Initialize DMA for I2C1 RX
    hdma_i2c1_rx.Instance = DMA1_Stream0;  // Check your STM32F401 reference manual for correct stream
    hdma_i2c1_rx.Init.Channel = DMA_CHANNEL_1;
    hdma_i2c1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_i2c1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_i2c1_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_i2c1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_i2c1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_i2c1_rx.Init.Mode = DMA_NORMAL;
    hdma_i2c1_rx.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_i2c1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

    if (HAL_DMA_Init(&hdma_i2c1_rx) != HAL_OK) {
        Error_Handler();
    }

    // Associate DMA with I2C
    __HAL_LINKDMA(&hi2c1, hdmarx, hdma_i2c1_rx);

    // Initialize DMA for I2C1 TX (optional, for completeness)
    hdma_i2c1_tx.Instance = DMA1_Stream6;  // Check your STM32F401 reference manual
    hdma_i2c1_tx.Init.Channel = DMA_CHANNEL_0;
    hdma_i2c1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_i2c1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_i2c1_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_i2c1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_i2c1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_i2c1_tx.Init.Mode = DMA_NORMAL;
    hdma_i2c1_tx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_i2c1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;

    if (HAL_DMA_Init(&hdma_i2c1_tx) != HAL_OK) {
        Error_Handler();
    }

    __HAL_LINKDMA(&hi2c1, hdmatx, hdma_i2c1_tx);
}

// I2C DMA Callback Functions (called from HAL)
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance == I2C1) {
        BMP390_DMA_RxCpltCallback(&bmp390);
    }
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance == I2C1) {
        BMP390_DMA_TxCpltCallback(&bmp390);
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance == I2C1) {
        BMP390_DMA_ErrorCallback(&bmp390);
    }
}

// DMA Interrupt Handlers
void DMA1_Stream0_IRQHandler(void) {
    HAL_DMA_IRQHandler(&hdma_i2c1_rx);
}

void DMA1_Stream6_IRQHandler(void) {
    HAL_DMA_IRQHandler(&hdma_i2c1_tx);
}

// Error Handler
void Error_Handler(void) {
    while (1) {
        // Handle error (e.g., toggle LED)
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(100);
    }
}
