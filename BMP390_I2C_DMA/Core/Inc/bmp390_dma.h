/*
 * bmp390_dma.h
 *
 *  Created on: Jan 17, 2026
 *      Author: enzoc
 */

#ifndef BMP390_DMA_H
#define BMP390_DMA_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

// BMP390 I2C Address
#define BMP390_I2C_ADDR             0x77

// Register Map (same as before, included for completeness)
#define BMP390_REG_CHIP_ID          0x00
#define BMP390_REG_DATA_0           0x04
#define BMP390_REG_PWR_CTRL         0x1B
#define BMP390_REG_OSR              0x1C
#define BMP390_REG_CONFIG           0x1F
#define BMP390_REG_TRIM_PARAMS      0x31

// Chip ID Value
#define BMP390_CHIP_ID              0x60

// Power Modes
#define BMP390_SLEEP_MODE           0x00
#define BMP390_FORCED_MODE          0x01
#define BMP390_NORMAL_MODE          0x03

// Oversampling Settings
#define BMP390_OSR_1X               0x01
#define BMP390_OSR_2X               0x02
#define BMP390_OSR_4X               0x03

// Filter Coefficient
#define BMP390_IIR_FILTER_COEF_3    0x02

// DMA States
typedef enum {
    BMP390_DMA_IDLE,
    BMP390_DMA_BUSY,
    BMP390_DMA_COMPLETE,
    BMP390_DMA_ERROR
} BMP390_DMA_State;

// Callback function type
typedef void (*BMP390_DMA_Callback)(void);

// Data Structure for BMP390 with DMA support
typedef struct {
    // Sensor data
    float temperature;
    float pressure;
    float altitude;

    // I2C and DMA handles
    I2C_HandleTypeDef *i2c_handle;
    DMA_HandleTypeDef *dma_rx_handle;
    DMA_HandleTypeDef *dma_tx_handle;

    // Calibration data
    uint16_t calib_data[21];

    // DMA buffers
    uint8_t tx_buffer[2];
    uint8_t rx_buffer[6];
    uint8_t calib_buffer[21];

    // DMA state management
    volatile BMP390_DMA_State dma_state;
    volatile uint8_t dma_transfer_complete;

    // Callback function
    BMP390_DMA_Callback data_ready_callback;

    // Timing control
    uint32_t last_read_time;
    uint32_t read_interval_ms;

} BMP390_DMA_HandleTypeDef;

// Calibration parameters
typedef struct {
    double T1, T2, T3;
    double P1, P2, P3, P4, P5, P6, P7, P8, P9, P10, P11;
} BMP390_CalibParams;

// Function Prototypes
HAL_StatusTypeDef BMP390_DMA_Init(BMP390_DMA_HandleTypeDef *bmp,
                                  I2C_HandleTypeDef *hi2c,
                                  DMA_HandleTypeDef *hdma_rx,
                                  DMA_HandleTypeDef *hdma_tx);

HAL_StatusTypeDef BMP390_DMA_StartCalibrationRead(BMP390_DMA_HandleTypeDef *bmp);
HAL_StatusTypeDef BMP390_DMA_StartDataRead(BMP390_DMA_HandleTypeDef *bmp);
HAL_StatusTypeDef BMP390_DMA_ProcessData(BMP390_DMA_HandleTypeDef *bmp);
HAL_StatusTypeDef BMP390_DMA_SetCallback(BMP390_DMA_HandleTypeDef *bmp, BMP390_DMA_Callback callback);
HAL_StatusTypeDef BMP390_DMA_AutoPolling_Start(BMP390_DMA_HandleTypeDef *bmp, uint32_t interval_ms);
void BMP390_DMA_AutoPolling_Process(BMP390_DMA_HandleTypeDef *bmp);

// Legacy functions (blocking mode)
HAL_StatusTypeDef BMP390_ReadTemperaturePressure(BMP390_DMA_HandleTypeDef *bmp);
HAL_StatusTypeDef BMP390_CalculateAltitude(BMP390_DMA_HandleTypeDef *bmp, float sea_level_pressure);

// DMA Callback handlers (to be called from HAL_I2C_MemRxCpltCallback)
void BMP390_DMA_RxCpltCallback(BMP390_DMA_HandleTypeDef *bmp);
void BMP390_DMA_TxCpltCallback(BMP390_DMA_HandleTypeDef *bmp);
void BMP390_DMA_ErrorCallback(BMP390_DMA_HandleTypeDef *bmp);

#endif /* BMP390_DMA_H */
