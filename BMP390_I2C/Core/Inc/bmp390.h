#ifndef BMP390_H
#define BMP390_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

// BMP390 I2C Address
#define BMP390_I2C_ADDR             0x77

// BMP390 Register Map
#define BMP390_REG_CHIP_ID          0x00
#define BMP390_REG_ERR_REG          0x02
#define BMP390_REG_STATUS           0x03
#define BMP390_REG_DATA_0           0x04
#define BMP390_REG_DATA_1           0x05
#define BMP390_REG_DATA_2           0x06
#define BMP390_REG_DATA_3           0x07
#define BMP390_REG_DATA_4           0x08
#define BMP390_REG_DATA_5           0x09
#define BMP390_REG_SENSORTIME_0     0x0C
#define BMP390_REG_SENSORTIME_1     0x0D
#define BMP390_REG_SENSORTIME_2     0x0E
#define BMP390_REG_EVENT            0x10
#define BMP390_REG_INT_STATUS       0x11
#define BMP390_REG_FIFO_LENGTH_0    0x12
#define BMP390_REG_FIFO_LENGTH_1    0x13
#define BMP390_REG_FIFO_DATA        0x14
#define BMP390_REG_FIFO_WM_0        0x15
#define BMP390_REG_FIFO_WM_1        0x16
#define BMP390_REG_FIFO_CONFIG_1    0x17
#define BMP390_REG_FIFO_CONFIG_2    0x18
#define BMP390_REG_INT_CTRL         0x19
#define BMP390_REG_IF_CONF          0x1A
#define BMP390_REG_PWR_CTRL         0x1B
#define BMP390_REG_OSR              0x1C
#define BMP390_REG_ODR              0x1D
#define BMP390_REG_CONFIG           0x1F
#define BMP390_REG_TRIM_PARAMS      0x31
#define BMP390_REG_CMD              0x7E

// Chip ID Value
#define BMP390_CHIP_ID              0x60

// Power Modes
#define BMP390_SLEEP_MODE           0x00
#define BMP390_FORCED_MODE          0x01
#define BMP390_NORMAL_MODE          0x03

// Oversampling Settings
#define BMP390_OSR_NONE             0x00
#define BMP390_OSR_1X               0x01
#define BMP390_OSR_2X               0x02
#define BMP390_OSR_4X               0x03
#define BMP390_OSR_8X               0x04
#define BMP390_OSR_16X              0x05
#define BMP390_OSR_32X              0x06

// Filter Coefficient
#define BMP390_IIR_FILTER_DISABLE   0x00
#define BMP390_IIR_FILTER_COEF_1    0x01
#define BMP390_IIR_FILTER_COEF_3    0x02
#define BMP390_IIR_FILTER_COEF_7    0x03
#define BMP390_IIR_FILTER_COEF_15   0x04
#define BMP390_IIR_FILTER_COEF_31   0x05
#define BMP390_IIR_FILTER_COEF_63   0x06
#define BMP390_IIR_FILTER_COEF_127  0x07

// Data Structure for BMP390
typedef struct {
    float temperature;
    float pressure;
    float altitude;
    I2C_HandleTypeDef *i2c_handle;
    uint16_t calib_data[21];  // Calibration data storage
} BMP390_HandleTypeDef;

// Calibration parameters structure
typedef struct {
    double T1, T2, T3;
    double P1, P2, P3, P4, P5, P6, P7, P8, P9, P10, P11;
} BMP390_CalibParams;

// Function Prototypes
HAL_StatusTypeDef BMP390_Init(BMP390_HandleTypeDef *bmp, I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef BMP390_ReadID(BMP390_HandleTypeDef *bmp, uint8_t *chip_id);
HAL_StatusTypeDef BMP390_ReadCalibrationData(BMP390_HandleTypeDef *bmp);
HAL_StatusTypeDef BMP390_SetPowerMode(BMP390_HandleTypeDef *bmp, uint8_t mode);
HAL_StatusTypeDef BMP390_SetOversampling(BMP390_HandleTypeDef *bmp, uint8_t temp_osr, uint8_t press_osr);
HAL_StatusTypeDef BMP390_SetFilter(BMP390_HandleTypeDef *bmp, uint8_t filter_coef);
HAL_StatusTypeDef BMP390_ReadTemperaturePressure(BMP390_HandleTypeDef *bmp);
HAL_StatusTypeDef BMP390_CalculateAltitude(BMP390_HandleTypeDef *bmp, float sea_level_pressure);
float BMP390_CalculateSeaLevelPressure(float pressure, float altitude, float temperature);

#endif /* BMP390_H */
