/*
 * bmp390.c
 *
 *  Created on: Jan 18, 2026
 *      Author: enzoc
 */

#include "bmp390.h"
#include "math.h"
#include "string.h"

// Private function prototypes
static void CS_Select(BMP390_Handle_t *dev);
static void CS_Deselect(BMP390_Handle_t *dev);
static double BMP390_CompensateTemperature(BMP390_Handle_t *dev, uint32_t raw_temp);
static double BMP390_CompensatePressure(BMP390_Handle_t *dev, uint32_t raw_press);

// CS control functions
static void CS_Select(BMP390_Handle_t *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
}

static void CS_Deselect(BMP390_Handle_t *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
}

// SPI Read/Write functions
uint8_t BMP390_ReadRegister(BMP390_Handle_t *dev, uint8_t reg, uint8_t *data, uint16_t len) {
    uint8_t tx_data = reg | 0x80; // Set read bit
    uint8_t status = HAL_OK;

    CS_Select(dev);

    // Send register address
    if (HAL_SPI_Transmit(dev->hspi, &tx_data, 1, 100) != HAL_OK) {
        CS_Deselect(dev);
        return HAL_ERROR;
    }

    // Receive data
    if (HAL_SPI_Receive(dev->hspi, data, len, 100) != HAL_OK) {
        status = HAL_ERROR;
    }

    CS_Deselect(dev);
    return status;
}

uint8_t BMP390_WriteRegister(BMP390_Handle_t *dev, uint8_t reg, uint8_t *data, uint16_t len) {
    uint8_t status = HAL_OK;
    uint8_t tx_buffer[32];

    if (len > 31) return HAL_ERROR; // Buffer limit

    tx_buffer[0] = reg & 0x7F; // Clear write bit
    memcpy(&tx_buffer[1], data, len);

    CS_Select(dev);

    if (HAL_SPI_Transmit(dev->hspi, tx_buffer, len + 1, 100) != HAL_OK) {
        status = HAL_ERROR;
    }

    CS_Deselect(dev);
    return status;
}

uint8_t BMP390_ReadRegister8(BMP390_Handle_t *dev, uint8_t reg, uint8_t *data) {
    return BMP390_ReadRegister(dev, reg, data, 1);
}

uint8_t BMP390_WriteRegister8(BMP390_Handle_t *dev, uint8_t reg, uint8_t data) {
    return BMP390_WriteRegister(dev, reg, &data, 1);
}

// Initialization function
uint8_t BMP390_Init(BMP390_Handle_t *dev, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin) {
    dev->hspi = hspi;
    dev->cs_port = cs_port;
    dev->cs_pin = cs_pin;
    dev->temperature = 0;
    dev->pressure = 0;
    dev->altitude = 0;

    // Reset the sensor
    BMP390_WriteRegister8(dev, 0x7E, 0xB6);
    HAL_Delay(10);

    // Check chip ID
    if (!BMP390_ReadID(dev)) {
        return HAL_ERROR;
    }

    // Read calibration data
    if (!BMP390_ReadCalibrationData(dev)) {
        return HAL_ERROR;
    }

    return HAL_OK;
}

// Read Chip ID
uint8_t BMP390_ReadID(BMP390_Handle_t *dev) {
    uint8_t chip_id = 0;

    if (BMP390_ReadRegister8(dev, BMP390_CHIP_ID_REG, &chip_id) != HAL_OK) {
        return 0;
    }

    return (chip_id == BMP390_CHIP_ID);
}

// Read calibration data
uint8_t BMP390_ReadCalibrationData(BMP390_Handle_t *dev) {
    uint8_t calib_data[21] = {0};

    // Read calibration coefficients (21 bytes starting from 0x31)
    if (BMP390_ReadRegister(dev, BMP390_CALIB_DATA_REG, calib_data, 21) != HAL_OK) {
        return 0;
    }

    // Parse temperature calibration coefficients
    dev->calib.T1 = (double)((uint16_t)calib_data[1] << 8 | calib_data[0]);
    dev->calib.T2 = (double)((uint16_t)calib_data[3] << 8 | calib_data[2]);
    dev->calib.T3 = (double)((int8_t)calib_data[4]);

    // Parse pressure calibration coefficients
    dev->calib.P1 = (double)((int16_t)(calib_data[6] << 8 | calib_data[5]));
    dev->calib.P2 = (double)((int16_t)(calib_data[8] << 8 | calib_data[7]));
    dev->calib.P3 = (double)((int8_t)calib_data[9]);
    dev->calib.P4 = (double)((int8_t)calib_data[10]);
    dev->calib.P5 = (double)((uint16_t)calib_data[12] << 8 | calib_data[11]);
    dev->calib.P6 = (double)((uint16_t)calib_data[14] << 8 | calib_data[13]);
    dev->calib.P7 = (double)((int8_t)calib_data[15]);
    dev->calib.P8 = (double)((int8_t)calib_data[16]);
    dev->calib.P9 = (double)((int16_t)(calib_data[18] << 8 | calib_data[17]));
    dev->calib.P10 = (double)((int8_t)calib_data[19]);
    dev->calib.P11 = (double)((int8_t)calib_data[20]);

    return 1;
}

// Configure sensor
uint8_t BMP390_Configure(BMP390_Handle_t *dev, uint8_t os_temp, uint8_t os_press, uint8_t odr, uint8_t iir_filter) {
    uint8_t config = 0;

    // Set OSR register
    uint8_t osr_reg = (os_temp << 3) | os_press;
    if (BMP390_WriteRegister8(dev, BMP390_OSR_REG, osr_reg) != HAL_OK) {
        return 0;
    }

    // Set ODR register
    if (BMP390_WriteRegister8(dev, BMP390_ODR_REG, odr) != HAL_OK) {
        return 0;
    }

    // Set config register (IIR filter)
    config = (iir_filter << 1);
    if (BMP390_WriteRegister8(dev, BMP390_CONFIG_REG, config) != HAL_OK) {
        return 0;
    }

    return 1;
}

// Set power mode
uint8_t BMP390_SetPowerMode(BMP390_Handle_t *dev, uint8_t mode) {
    uint8_t pwr_ctrl = 0;

    // Read current PWR_CTRL register
    if (BMP390_ReadRegister8(dev, BMP390_PWR_CTRL_REG, &pwr_ctrl) != HAL_OK) {
        return 0;
    }

    // Clear mode bits and set new mode
    pwr_ctrl &= ~0x03;
    pwr_ctrl |= mode;

    // Enable pressure and temperature sensors
    pwr_ctrl |= (0x01 << 4) | (0x01 << 5); // Enable temp and press

    // Write back
    if (BMP390_WriteRegister8(dev, BMP390_PWR_CTRL_REG, pwr_ctrl) != HAL_OK) {
        return 0;
    }

    return 1;
}

// Temperature compensation (private function)
static double BMP390_CompensateTemperature(BMP390_Handle_t *dev, uint32_t raw_temp) {
    double partial_data1;
    double partial_data2;

    partial_data1 = (double)(raw_temp - dev->calib.T1);
    partial_data2 = (double)(partial_data1 * dev->calib.T2);

    dev->calib.t_lin = partial_data2 + (partial_data1 * partial_data1) * dev->calib.T3;

    return dev->calib.t_lin;
}

// Pressure compensation (private function)
static double BMP390_CompensatePressure(BMP390_Handle_t *dev, uint32_t raw_press) {
    double partial_data1;
    double partial_data2;
    double partial_data3;
    double partial_data4;
    double partial_out1;
    double partial_out2;

    partial_data1 = dev->calib.P6 * dev->calib.t_lin;
    partial_data2 = dev->calib.P7 * (dev->calib.t_lin * dev->calib.t_lin);
    partial_data3 = dev->calib.P8 * (dev->calib.t_lin * dev->calib.t_lin * dev->calib.t_lin);
    partial_out1 = dev->calib.P5 + partial_data1 + partial_data2 + partial_data3;

    partial_data1 = dev->calib.P2 * dev->calib.t_lin;
    partial_data2 = dev->calib.P3 * (dev->calib.t_lin * dev->calib.t_lin);
    partial_data3 = dev->calib.P4 * (dev->calib.t_lin * dev->calib.t_lin * dev->calib.t_lin);
    partial_out2 = (double)raw_press * (dev->calib.P1 + partial_data1 + partial_data2 + partial_data3);

    partial_data1 = (double)raw_press * (double)raw_press;
    partial_data2 = dev->calib.P9 + dev->calib.P10 * dev->calib.t_lin;
    partial_data3 = partial_data1 * partial_data2;
    partial_data4 = partial_data3 + ((double)raw_press * (double)raw_press * (double)raw_press) * dev->calib.P11;

    return partial_out1 + partial_out2 + partial_data4;
}

// Read data from sensor
uint8_t BMP390_ReadData(BMP390_Handle_t *dev) {
    uint8_t data[6] = {0};
    uint32_t raw_temp, raw_press;

    // Read 6 bytes of data (3 for pressure, 3 for temperature)
    if (BMP390_ReadRegister(dev, BMP390_DATA_0_REG, data, 6) != HAL_OK) {
        return 0;
    }

    // Combine pressure bytes
    raw_press = (uint32_t)data[2] << 16 | (uint32_t)data[1] << 8 | data[0];

    // Combine temperature bytes
    raw_temp = (uint32_t)data[5] << 16 | (uint32_t)data[4] << 8 | data[3];

    // Compensate temperature
    double temp_c = BMP390_CompensateTemperature(dev, raw_temp);
    dev->temperature = (float)(temp_c);

    // Compensate pressure
    double press_pa = BMP390_CompensatePressure(dev, raw_press);
    dev->pressure = (float)(press_pa / 100.0); // Convert to hPa

    return 1;
}

// Get temperature
float BMP390_GetTemperature(BMP390_Handle_t *dev) {
    return dev->temperature;
}

// Get pressure
float BMP390_GetPressure(BMP390_Handle_t *dev) {
    return dev->pressure;
}

// Calculate altitude
void BMP390_CalculateAltitude(BMP390_Handle_t *dev, float sea_level_pressure) {
    float atmospheric = dev->pressure * 100.0f; // Convert back to Pa
    dev->altitude = 44330.0f * (1.0f - powf(atmospheric / (sea_level_pressure * 100.0f), 0.1903f));
}

// Get altitude
float BMP390_GetAltitude(BMP390_Handle_t *dev, float sea_level_pressure) {
    BMP390_CalculateAltitude(dev, sea_level_pressure);
    return dev->altitude;
}
