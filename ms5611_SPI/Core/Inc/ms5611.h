/*
 * ms5611.h
 *
 *  Created on: Jan 19, 2026
 *      Author: enzoc
 */

#ifndef __MS5611_H
#define __MS5611_H

#include "stm32f4xx_hal.h"

typedef struct {
    uint16_t C[7];   // Use C[1]..C[6]
    uint32_t D1;
    uint32_t D2;
    int32_t  TEMP;  // 0.01 °C
    int32_t  P;     // Pa
} MS5611_HandleTypeDef;

HAL_StatusTypeDef MS5611_Init(SPI_HandleTypeDef *hspi,
                              GPIO_TypeDef *CS_Port,
                              uint16_t CS_Pin,
                              MS5611_HandleTypeDef *dev);
HAL_StatusTypeDef MS5611_Read(MS5611_HandleTypeDef *dev);
float MS5611_GetTemperatureC(MS5611_HandleTypeDef *dev);
float MS5611_GetPressurePa(MS5611_HandleTypeDef *dev);
float MS5611_GetAltitudeM(MS5611_HandleTypeDef *dev, float seaLevelPa);

#endif
