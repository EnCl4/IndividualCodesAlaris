/*
 * bmp390_dma.c
 *
 *  Created on: Jan 17, 2026
 *      Author: enzoc
 */

#include "bmp390_dma.h"
#include <math.h>
#include <string.h>

// Private function prototypes
static HAL_StatusTypeDef BMP390_WriteRegister_DMA(BMP390_DMA_HandleTypeDef *bmp, uint8_t reg, uint8_t data);
static void BMP390_ParseCalibrationData(BMP390_DMA_HandleTypeDef *bmp, BMP390_CalibParams *calib);
static double BMP390_CompensateTemperature(BMP390_CalibParams *calib, uint32_t uncomp_temp);
static double BMP390_CompensatePressure(BMP390_CalibParams *calib, uint32_t uncomp_press, double comp_temp);

// Initialize BMP390 with DMA support
HAL_StatusTypeDef BMP390_DMA_Init(BMP390_DMA_HandleTypeDef *bmp,
                                  I2C_HandleTypeDef *hi2c,
                                  DMA_HandleTypeDef *hdma_rx,
                                  DMA_HandleTypeDef *hdma_tx) {
    HAL_StatusTypeDef status;
    uint8_t chip_id;

    // Initialize handle
    memset(bmp, 0, sizeof(BMP390_DMA_HandleTypeDef));

    // Store handles
    bmp->i2c_handle = hi2c;
    bmp->dma_rx_handle = hdma_rx;
    bmp->dma_tx_handle = hdma_tx;

    // Initialize state
    bmp->dma_state = BMP390_DMA_IDLE;
    bmp->dma_transfer_complete = 1;  // Start as complete

    // Associate DMA with I2C
    __HAL_LINKDMA(hi2c, hdmarx, *hdma_rx);
    __HAL_LINKDMA(hi2c, hdmatx, *hdma_tx);

    // Enable I2C DMA requests
    SET_BIT(hi2c->Instance->CR1, I2C_CR1_RXDMAEN | I2C_CR1_TXDMAEN);

    // Check device ID (blocking for initialization)
    uint8_t id_reg = BMP390_REG_CHIP_ID;

    // Write register address
    status = HAL_I2C_Master_Transmit(hi2c, (BMP390_I2C_ADDR << 1), &id_reg, 1, HAL_MAX_DELAY);
    if (status != HAL_OK) return status;

    // Read chip ID
    status = HAL_I2C_Master_Receive(hi2c, (BMP390_I2C_ADDR << 1), &chip_id, 1, HAL_MAX_DELAY);
    if (status != HAL_OK || chip_id != BMP390_CHIP_ID) {
        return HAL_ERROR;
    }

    // Read calibration data using DMA
    status = BMP390_DMA_StartCalibrationRead(bmp);
    if (status != HAL_OK) {
        return status;
    }

    // Wait for calibration data (blocking during init)
    while (bmp->dma_state == BMP390_DMA_BUSY) {
        // Could add timeout here
    }

    if (bmp->dma_state != BMP390_DMA_COMPLETE) {
        return HAL_ERROR;
    }

    // Configure sensor (blocking for setup)
    // Set oversampling: Temperature 2x, Pressure 4x
    uint8_t osr_data = (BMP390_OSR_4X << 3) | BMP390_OSR_2X;
    status = HAL_I2C_Mem_Write(hi2c, (BMP390_I2C_ADDR << 1),
                              BMP390_REG_OSR, I2C_MEMADD_SIZE_8BIT,
                              &osr_data, 1, HAL_MAX_DELAY);
    if (status != HAL_OK) return status;

    // Set IIR filter coefficient to 3
    uint8_t filter_data = (BMP390_IIR_FILTER_COEF_3 << 1);
    status = HAL_I2C_Mem_Write(hi2c, (BMP390_I2C_ADDR << 1),
                              BMP390_REG_CONFIG, I2C_MEMADD_SIZE_8BIT,
                              &filter_data, 1, HAL_MAX_DELAY);
    if (status != HAL_OK) return status;

    // Set to normal mode
    status = HAL_I2C_Mem_Write(hi2c, (BMP390_I2C_ADDR << 1),
                              BMP390_REG_PWR_CTRL, I2C_MEMADD_SIZE_8BIT,
                              (uint8_t[]){BMP390_NORMAL_MODE}, 1, HAL_MAX_DELAY);

    bmp->dma_state = BMP390_DMA_IDLE;
    return status;
}

// Start calibration data read using DMA
HAL_StatusTypeDef BMP390_DMA_StartCalibrationRead(BMP390_DMA_HandleTypeDef *bmp) {
    if (bmp->dma_state != BMP390_DMA_IDLE) {
        return HAL_BUSY;
    }

    bmp->dma_state = BMP390_DMA_BUSY;
    bmp->dma_transfer_complete = 0;

    // Start DMA read of calibration data (21 bytes starting from trim params)
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read_DMA(bmp->i2c_handle,
                                                   (BMP390_I2C_ADDR << 1),
                                                   BMP390_REG_TRIM_PARAMS,
                                                   I2C_MEMADD_SIZE_8BIT,
                                                   bmp->calib_buffer,
                                                   21);

    if (status != HAL_OK) {
        bmp->dma_state = BMP390_DMA_ERROR;
        return status;
    }

    return HAL_OK;
}

// Start sensor data read using DMA (non-blocking)
HAL_StatusTypeDef BMP390_DMA_StartDataRead(BMP390_DMA_HandleTypeDef *bmp) {
    if (bmp->dma_state != BMP390_DMA_IDLE) {
        return HAL_BUSY;
    }

    bmp->dma_state = BMP390_DMA_BUSY;
    bmp->dma_transfer_complete = 0;

    // Start DMA read of temperature and pressure data (6 bytes)
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read_DMA(bmp->i2c_handle,
                                                   (BMP390_I2C_ADDR << 1),
                                                   BMP390_REG_DATA_0,
                                                   I2C_MEMADD_SIZE_8BIT,
                                                   bmp->rx_buffer,
                                                   6);

    if (status != HAL_OK) {
        bmp->dma_state = BMP390_DMA_ERROR;
        return status;
    }

    return HAL_OK;
}

// Process data after DMA transfer is complete
HAL_StatusTypeDef BMP390_DMA_ProcessData(BMP390_DMA_HandleTypeDef *bmp) {
    if (bmp->dma_state != BMP390_DMA_COMPLETE) {
        return HAL_ERROR;
    }

    // Parse raw data (24-bit values)
    uint32_t uncomp_press = ((uint32_t)bmp->rx_buffer[2] << 16) |
                           ((uint32_t)bmp->rx_buffer[1] << 8) |
                           bmp->rx_buffer[0];

    uint32_t uncomp_temp = ((uint32_t)bmp->rx_buffer[5] << 16) |
                          ((uint32_t)bmp->rx_buffer[4] << 8) |
                          bmp->rx_buffer[3];

    // Parse calibration data
    BMP390_CalibParams calib;
    BMP390_ParseCalibrationData(bmp, &calib);

    // Compensate temperature
    double comp_temp = BMP390_CompensateTemperature(&calib, uncomp_temp);

    // Compensate pressure
    double comp_press = BMP390_CompensatePressure(&calib, uncomp_press, comp_temp);

    // Store compensated values
    bmp->temperature = (float)comp_temp;
    bmp->pressure = (float)comp_press;

    bmp->dma_state = BMP390_DMA_IDLE;
    return HAL_OK;
}

// Set callback for when data is ready
HAL_StatusTypeDef BMP390_DMA_SetCallback(BMP390_DMA_HandleTypeDef *bmp, BMP390_DMA_Callback callback) {
    bmp->data_ready_callback = callback;
    return HAL_OK;
}

// Start auto-polling mode (calls callback when data is ready)
HAL_StatusTypeDef BMP390_DMA_AutoPolling_Start(BMP390_DMA_HandleTypeDef *bmp, uint32_t interval_ms) {
    bmp->read_interval_ms = interval_ms;
    bmp->last_read_time = HAL_GetTick();

    // Start first read
    return BMP390_DMA_StartDataRead(bmp);
}

// Process auto-polling (call in main loop)
void BMP390_DMA_AutoPolling_Process(BMP390_DMA_HandleTypeDef *bmp) {
    uint32_t current_time = HAL_GetTick();

    // Check if it's time for a new reading
    if ((current_time - bmp->last_read_time) >= bmp->read_interval_ms) {
        // Start new read if DMA is idle
        if (bmp->dma_state == BMP390_DMA_IDLE) {
            BMP390_DMA_StartDataRead(bmp);
            bmp->last_read_time = current_time;
        }
    }

    // Process completed data
    if (bmp->dma_state == BMP390_DMA_COMPLETE) {
        BMP390_DMA_ProcessData(bmp);

        // Call callback if set
        if (bmp->data_ready_callback != NULL) {
            bmp->data_ready_callback();
        }
    }
}

// Parse calibration data from buffer
static void BMP390_ParseCalibrationData(BMP390_DMA_HandleTypeDef *bmp, BMP390_CalibParams *calib) {
    // Copy calibration data from buffer to local storage
    for (int i = 0; i < 21; i++) {
        bmp->calib_data[i] = bmp->calib_buffer[i];
    }

    // Temperature calibration parameters
    uint16_t T1 = (bmp->calib_data[0] | (bmp->calib_data[1] << 8));
    uint16_t T2 = (bmp->calib_data[2] | (bmp->calib_data[3] << 8));
    int8_t T3 = (int8_t)bmp->calib_data[4];

    // Pressure calibration parameters
    int16_t P1 = (int16_t)(bmp->calib_data[5] | (bmp->calib_data[6] << 8));
    int16_t P2 = (int16_t)(bmp->calib_data[7] | (bmp->calib_data[8] << 8));
    int8_t P3 = (int8_t)bmp->calib_data[9];
    int8_t P4 = (int8_t)bmp->calib_data[10];
    uint16_t P5 = (bmp->calib_data[11] | (bmp->calib_data[12] << 8));
    uint16_t P6 = (bmp->calib_data[13] | (bmp->calib_data[14] << 8));
    int8_t P7 = (int8_t)bmp->calib_data[15];
    int8_t P8 = (int8_t)bmp->calib_data[16];
    int16_t P9 = (int16_t)(bmp->calib_data[17] | (bmp->calib_data[18] << 8));
    int8_t P10 = (int8_t)bmp->calib_data[19];
    int8_t P11 = (int8_t)bmp->calib_data[20];

    // Store in calibration structure
    calib->T1 = T1 / pow(2, -8);
    calib->T2 = T2 / pow(2, 30);
    calib->T3 = T3 / pow(2, 48);

    calib->P1 = (P1 - pow(2, 14)) / pow(2, 20);
    calib->P2 = (P2 - pow(2, 14)) / pow(2, 29);
    calib->P3 = P3 / pow(2, 32);
    calib->P4 = P4 / pow(2, 37);
    calib->P5 = P5 / pow(2, -3);
    calib->P6 = P6 / pow(2, 6);
    calib->P7 = P7 / pow(2, 8);
    calib->P8 = P8 / pow(2, 15);
    calib->P9 = P9 / pow(2, 48);
    calib->P10 = P10 / pow(2, 48);
    calib->P11 = P11 / pow(2, 65);
}

// Compensate temperature
static double BMP390_CompensateTemperature(BMP390_CalibParams *calib, uint32_t uncomp_temp) {
    double partial_data1 = uncomp_temp - calib->T1;
    double partial_data2 = partial_data1 * calib->T2;

    return partial_data2 + partial_data1 * partial_data1 * calib->T3;
}

// Compensate pressure
static double BMP390_CompensatePressure(BMP390_CalibParams *calib, uint32_t uncomp_press, double comp_temp) {
    double partial_data1 = calib->P6 * comp_temp;
    double partial_data2 = calib->P7 * (comp_temp * comp_temp);
    double partial_data3 = calib->P8 * (comp_temp * comp_temp * comp_temp);
    double partial_out1 = calib->P5 + partial_data1 + partial_data2 + partial_data3;

    partial_data1 = calib->P2 * comp_temp;
    partial_data2 = calib->P3 * (comp_temp * comp_temp);
    partial_data3 = calib->P4 * (comp_temp * comp_temp * comp_temp);
    double partial_out2 = uncomp_press * (calib->P1 + partial_data1 + partial_data2 + partial_data3);

    partial_data1 = uncomp_press * uncomp_press;
    partial_data2 = calib->P9 + calib->P10 * comp_temp;
    partial_data3 = partial_data1 * partial_data2;
    double partial_data4 = partial_data3 + (uncomp_press * uncomp_press * uncomp_press) * calib->P11;

    return partial_out1 + partial_out2 + partial_data4;
}

// DMA Callback handlers (to be called from HAL callbacks)
void BMP390_DMA_RxCpltCallback(BMP390_DMA_HandleTypeDef *bmp) {
    bmp->dma_transfer_complete = 1;
    bmp->dma_state = BMP390_DMA_COMPLETE;
}

void BMP390_DMA_TxCpltCallback(BMP390_DMA_HandleTypeDef *bmp) {
    // Not currently used for TX, but available if needed
    bmp->dma_state = BMP390_DMA_COMPLETE;
}

void BMP390_DMA_ErrorCallback(BMP390_DMA_HandleTypeDef *bmp) {
    bmp->dma_state = BMP390_DMA_ERROR;
}

// Blocking read (legacy function, for compatibility)
HAL_StatusTypeDef BMP390_ReadTemperaturePressure(BMP390_DMA_HandleTypeDef *bmp) {
    // Use DMA non-blocking
    HAL_StatusTypeDef status = BMP390_DMA_StartDataRead(bmp);
    if (status != HAL_OK) {
        return status;
    }

    // Wait for completion (timeout optional)
    while (bmp->dma_state == BMP390_DMA_BUSY) {
        // Can add timeout here
    }

    if (bmp->dma_state == BMP390_DMA_COMPLETE) {
        return BMP390_DMA_ProcessData(bmp);
    }

    return HAL_ERROR;
}

// Calculate altitude
HAL_StatusTypeDef BMP390_CalculateAltitude(BMP390_DMA_HandleTypeDef *bmp, float sea_level_pressure) {
    if (bmp->pressure <= 0) {
        return HAL_ERROR;
    }

    bmp->altitude = 44330.0f * (1.0f - powf((bmp->pressure / sea_level_pressure), 0.1903f));
    return HAL_OK;
}
