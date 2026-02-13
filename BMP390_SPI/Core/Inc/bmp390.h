/*
 * bmp390.h
 *
 *  Created on: Jan 18, 2026
 *      Author: enzoc
 */

#ifndef BMP390_H
#define BMP390_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

// BMP390 Register Addresses
#define BMP390_CHIP_ID_REG          0x00
#define BMP390_ERR_REG              0x02
#define BMP390_STATUS_REG           0x03
#define BMP390_DATA_0_REG           0x04
#define BMP390_DATA_1_REG           0x05
#define BMP390_DATA_2_REG           0x06
#define BMP390_DATA_3_REG           0x07
#define BMP390_DATA_4_REG           0x08
#define BMP390_DATA_5_REG           0x09
#define BMP390_SENSORTIME_0_REG     0x0C
#define BMP390_SENSORTIME_1_REG     0x0D
#define BMP390_SENSORTIME_2_REG     0x0E
#define BMP390_EVENT_REG            0x10
#define BMP390_INT_STATUS_REG       0x11
#define BMP390_FIFO_LENGTH_0_REG    0x12
#define BMP390_FIFO_LENGTH_1_REG    0x13
#define BMP390_FIFO_DATA_REG        0x14
#define BMP390_FIFO_WTM_0_REG       0x15
#define BMP390_FIFO_WTM_1_REG       0x16
#define BMP390_FIFO_CONFIG_1_REG    0x17
#define BMP390_FIFO_CONFIG_2_REG    0x18
#define BMP390_INT_CTRL_REG         0x19
#define BMP390_IF_CONF_REG          0x1A
#define BMP390_PWR_CTRL_REG         0x1B
#define BMP390_OSR_REG              0x1C
#define BMP390_ODR_REG              0x1D
#define BMP390_CONFIG_REG           0x1F
#define BMP390_CALIB_DATA_REG       0x31

// Chip ID
#define BMP390_CHIP_ID              0x60

// Power modes
#define BMP390_SLEEP_MODE           0x00
#define BMP390_FORCED_MODE          0x01
#define BMP390_NORMAL_MODE          0x03

// Oversampling settings
#define BMP390_OS_NONE              0x00
#define BMP390_OS_1X                0x01
#define BMP390_OS_2X                0x02
#define BMP390_OS_4X                0x03
#define BMP390_OS_8X                0x04
#define BMP390_OS_16X               0x05
#define BMP390_OS_32X               0x06

// IIR filter settings
#define BMP390_IIR_OFF              0x00
#define BMP390_IIR_1                0x01
#define BMP390_IIR_3                0x02
#define BMP390_IIR_7                0x03
#define BMP390_IIR_15               0x04
#define BMP390_IIR_31               0x05
#define BMP390_IIR_63               0x06
#define BMP390_IIR_127              0x07

// Output data rate
#define BMP390_ODR_200_HZ           0x00
#define BMP390_ODR_100_HZ           0x01
#define BMP390_ODR_50_HZ            0x02
#define BMP390_ODR_25_HZ            0x03
#define BMP390_ODR_12_5_HZ          0x04
#define BMP390_ODR_6_25_HZ          0x05
#define BMP390_ODR_3_1_HZ           0x06
#define BMP390_ODR_1_5_HZ           0x07
#define BMP390_ODR_0_78_HZ          0x08
#define BMP390_ODR_0_39_HZ          0x09
#define BMP390_ODR_0_2_HZ           0x0A
#define BMP390_ODR_0_1_HZ           0x0B
#define BMP390_ODR_0_05_HZ          0x0C
#define BMP390_ODR_0_02_HZ          0x0D
#define BMP390_ODR_0_01_HZ          0x0E
#define BMP390_ODR_0_006_HZ         0x0F
#define BMP390_ODR_0_003_HZ         0x10
#define BMP390_ODR_0_0015_HZ        0x11

// Calibration data structure
typedef struct {
    double T1, T2, T3;
    double P1, P2, P3, P4, P5, P6, P7, P8, P9, P10, P11;
    float t_lin;
} BMP390_Calibration_t;

// BMP390 handle structure
typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    BMP390_Calibration_t calib;
    float temperature;
    float pressure;
    float altitude;
} BMP390_Handle_t;

// Function prototypes
uint8_t BMP390_Init(BMP390_Handle_t *dev, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
uint8_t BMP390_ReadID(BMP390_Handle_t *dev);
uint8_t BMP390_ReadCalibrationData(BMP390_Handle_t *dev);
uint8_t BMP390_Configure(BMP390_Handle_t *dev, uint8_t os_temp, uint8_t os_press, uint8_t odr, uint8_t iir_filter);
uint8_t BMP390_SetPowerMode(BMP390_Handle_t *dev, uint8_t mode);
uint8_t BMP390_ReadData(BMP390_Handle_t *dev);
float BMP390_GetTemperature(BMP390_Handle_t *dev);
float BMP390_GetPressure(BMP390_Handle_t *dev);
float BMP390_GetAltitude(BMP390_Handle_t *dev, float sea_level_pressure);
void BMP390_CalculateAltitude(BMP390_Handle_t *dev, float sea_level_pressure);

// Helper functions
uint8_t BMP390_ReadRegister(BMP390_Handle_t *dev, uint8_t reg, uint8_t *data, uint16_t len);
uint8_t BMP390_WriteRegister(BMP390_Handle_t *dev, uint8_t reg, uint8_t *data, uint16_t len);
uint8_t BMP390_ReadRegister8(BMP390_Handle_t *dev, uint8_t reg, uint8_t *data);
uint8_t BMP390_WriteRegister8(BMP390_Handle_t *dev, uint8_t reg, uint8_t data);

#ifdef __cplusplus
}
#endif

#endif /* BMP390_H */
