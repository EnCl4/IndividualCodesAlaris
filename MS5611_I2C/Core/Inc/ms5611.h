/*
 * ms5611.h
 *
 *  Created on: Jan 19, 2026
 *      Author: enzoc
 */

#ifndef __MS5611_H
#define __MS5611_H

#include "stm32f4xx_hal.h"

#define MS5611_ADDR         (0x77 << 1)   // or 0x76<<1 depending on CSB pin

#define MS5611_RESET        0x1E
#define MS5611_ADC_READ     0x00
#define MS5611_PROM_READ    0xA0

#define MS5611_CONV_D1_4096 0x48   // Pressure OSR=4096
#define MS5611_CONV_D2_4096 0x58   // Temperature OSR=4096
#define MS5611_CONV_D1_256 0x40   // Pressure OSR=4096
#define MS5611_CONV_D2_256 0x50


typedef struct
{
    uint16_t C[7];     // Calibration coefficients C1..C6 (index 1..6 used)
    uint32_t D1;       // Raw pressure
    uint32_t D2;       // Raw temperature
    int32_t  TEMP;     // 0.01 °C
    int32_t  P;        // Pa
} MS5611_HandleTypeDef;

HAL_StatusTypeDef MS5611_Init(I2C_HandleTypeDef *hi2c, MS5611_HandleTypeDef *ms);
HAL_StatusTypeDef MS5611_Read(I2C_HandleTypeDef *hi2c, MS5611_HandleTypeDef *ms);
float MS5611_GetTemperature(MS5611_HandleTypeDef *ms);
float MS5611_GetPressure(MS5611_HandleTypeDef *ms);
float MS5611_GetAltitude(float pressure_pa);

#endif
