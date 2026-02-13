/*
 * bmp390.c
 *
 *  Created on: Jan 17, 2026
 *      Author: enzoc
 */


#include "bmp390.h"
#include <math.h>

// Private function prototypes
static HAL_StatusTypeDef BMP390_ReadRegister(BMP390_HandleTypeDef *bmp, uint8_t reg, uint8_t *data, uint16_t len);
static HAL_StatusTypeDef BMP390_WriteRegister(BMP390_HandleTypeDef *bmp, uint8_t reg, uint8_t data);
static void BMP390_ParseCalibrationData(BMP390_HandleTypeDef *bmp, BMP390_CalibParams *calib);
static double BMP390_CompensateTemperature(BMP390_CalibParams *calib, uint32_t uncomp_temp);
static double BMP390_CompensatePressure(BMP390_CalibParams *calib, uint32_t uncomp_press, double comp_temp);

// Read from BMP390 register
static HAL_StatusTypeDef BMP390_ReadRegister(BMP390_HandleTypeDef *bmp, uint8_t reg, uint8_t *data, uint16_t len) {
    return HAL_I2C_Mem_Read(bmp->i2c_handle, (BMP390_I2C_ADDR << 1), reg,
                           I2C_MEMADD_SIZE_8BIT, data, len, HAL_MAX_DELAY);
}

// Write to BMP390 register
static HAL_StatusTypeDef BMP390_WriteRegister(BMP390_HandleTypeDef *bmp, uint8_t reg, uint8_t data) {
    return HAL_I2C_Mem_Write(bmp->i2c_handle, (BMP390_I2C_ADDR << 1), reg,
                            I2C_MEMADD_SIZE_8BIT, &data, 1, HAL_MAX_DELAY);
}

// Initialize BMP390 sensor
HAL_StatusTypeDef BMP390_Init(BMP390_HandleTypeDef *bmp, I2C_HandleTypeDef *hi2c) {
    HAL_StatusTypeDef status;
    uint8_t chip_id;

    // Store I2C handle
    bmp->i2c_handle = hi2c;

    // Reset values
    bmp->temperature = 0.0;
    bmp->pressure = 0.0;
    bmp->altitude = 0.0;

    // Check device ID
    status = BMP390_ReadID(bmp, &chip_id);
    if (status != HAL_OK || chip_id != BMP390_CHIP_ID) {
        return HAL_ERROR;
    }

    // Read calibration data
    status = BMP390_ReadCalibrationData(bmp);
    if (status != HAL_OK) {
        return status;
    }

    // Set oversampling: Temperature 2x, Pressure 4x
    status = BMP390_SetOversampling(bmp, BMP390_OSR_2X, BMP390_OSR_4X);
    if (status != HAL_OK) {
        return status;
    }

    // Set IIR filter coefficient to 3
    status = BMP390_SetFilter(bmp, BMP390_IIR_FILTER_COEF_3);
    if (status != HAL_OK) {
        return status;
    }

    // Set to normal mode
    status = BMP390_SetPowerMode(bmp, BMP390_NORMAL_MODE);

    return status;
}

// Read Chip ID
HAL_StatusTypeDef BMP390_ReadID(BMP390_HandleTypeDef *bmp, uint8_t *chip_id) {
    return BMP390_ReadRegister(bmp, BMP390_REG_CHIP_ID, chip_id, 1);
}

// Read calibration data from sensor
HAL_StatusTypeDef BMP390_ReadCalibrationData(BMP390_HandleTypeDef *bmp) {
    HAL_StatusTypeDef status;
    uint8_t calib_data[21];

    // Read trim parameters
    status = BMP390_ReadRegister(bmp, BMP390_REG_TRIM_PARAMS, calib_data, 21);
    if (status != HAL_OK) {
        return status;
    }

    // Store calibration data
    for (int i = 0; i < 21; i++) {
        bmp->calib_data[i] = calib_data[i];
    }

    return HAL_OK;
}

// Parse calibration data
static void BMP390_ParseCalibrationData(BMP390_HandleTypeDef *bmp, BMP390_CalibParams *calib) {
    // Temperature calibration parameters (16-bit)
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

// Set power mode
HAL_StatusTypeDef BMP390_SetPowerMode(BMP390_HandleTypeDef *bmp, uint8_t mode) {
    uint8_t reg_data;
    HAL_StatusTypeDef status;

    // Read current PWR_CTRL register
    status = BMP390_ReadRegister(bmp, BMP390_REG_PWR_CTRL, &reg_data, 1);
    if (status != HAL_OK) {
        return status;
    }

    // Clear mode bits and set new mode
    reg_data &= ~0x03;  // Clear bits 0-1
    reg_data |= (mode & 0x03);

    // Write back
    return BMP390_WriteRegister(bmp, BMP390_REG_PWR_CTRL, reg_data);
}

// Set oversampling rates
HAL_StatusTypeDef BMP390_SetOversampling(BMP390_HandleTypeDef *bmp, uint8_t temp_osr, uint8_t press_osr) {
    uint8_t reg_data;

    // Configure temperature and pressure oversampling
    reg_data = (press_osr << 3) | temp_osr;

    return BMP390_WriteRegister(bmp, BMP390_REG_OSR, reg_data);
}

// Set IIR filter coefficient
HAL_StatusTypeDef BMP390_SetFilter(BMP390_HandleTypeDef *bmp, uint8_t filter_coef) {
    return BMP390_WriteRegister(bmp, BMP390_REG_CONFIG, (filter_coef << 1));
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

// Read temperature and pressure
HAL_StatusTypeDef BMP390_ReadTemperaturePressure(BMP390_HandleTypeDef *bmp) {
    HAL_StatusTypeDef status;
    uint8_t data[6];
    uint32_t uncomp_temp, uncomp_press;
    BMP390_CalibParams calib;
    double comp_temp, comp_press;

    // Check if data is ready
    uint8_t status_reg;
    status = BMP390_ReadRegister(bmp, BMP390_REG_STATUS, &status_reg, 1);
    if (status != HAL_OK) {
        return status;
    }

    if (!(status_reg & 0x40)) {  // Check DRDY_TEMP bit
        return HAL_ERROR;
    }

    if (!(status_reg & 0x20)) {  // Check DRDY_PRESS bit
        return HAL_ERROR;
    }

    // Read temperature and pressure data (6 bytes)
    status = BMP390_ReadRegister(bmp, BMP390_REG_DATA_0, data, 6);
    if (status != HAL_OK) {
        return status;
    }

    // Parse data (24-bit values)
    uncomp_press = (data[2] << 16) | (data[1] << 8) | data[0];
    uncomp_temp = (data[5] << 16) | (data[4] << 8) | data[3];

    // Parse calibration data
    BMP390_ParseCalibrationData(bmp, &calib);

    // Compensate temperature
    comp_temp = BMP390_CompensateTemperature(&calib, uncomp_temp);

    // Compensate pressure
    comp_press = BMP390_CompensatePressure(&calib, uncomp_press, comp_temp);

    // Store compensated values
    bmp->temperature = comp_temp;
    bmp->pressure = comp_press;

    return HAL_OK;
}

// Calculate altitude from pressure
HAL_StatusTypeDef BMP390_CalculateAltitude(BMP390_HandleTypeDef *bmp, float sea_level_pressure) {
    if (bmp->pressure <= 0) {
        return HAL_ERROR;
    }

    // Standard atmosphere formula
    bmp->altitude = 44330.0 * (1.0 - pow((bmp->pressure / sea_level_pressure), 0.1903));

    return HAL_OK;
}

// Calculate sea level pressure from altitude
float BMP390_CalculateSeaLevelPressure(float pressure, float altitude, float temperature) {
    // Convert temperature to Kelvin
    float temp_k = temperature + 273.15;

    // Sea level pressure calculation
    return pressure / pow(1 - (altitude / 44330.0), 5.255);
}
