/*
 * bmp280.h
 *
 *  Created on: Jan 19, 2026
 *      Author: enzoc
 */

#ifndef __BMP280_H
#define __BMP280_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define BMP280_I2C_ADDR   (0x76 << 1)   // or 0x77<<1 depending on SDO pin

/* Registers */
#define BMP280_REG_ID        0xD0
#define BMP280_REG_RESET     0xE0
#define BMP280_REG_STATUS    0xF3
#define BMP280_REG_CTRL_MEAS 0xF4
#define BMP280_REG_CONFIG    0xF5
#define BMP280_REG_PRESS_MSB 0xF7
#define BMP280_REG_TEMP_MSB  0xFA

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;

    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
} BMP280_CalibData;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    BMP280_CalibData calib;
    int32_t t_fine;
} BMP280_HandleTypeDef;

/* API */
HAL_StatusTypeDef BMP280_Init(BMP280_HandleTypeDef *bmp, I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef BMP280_ReadTemperaturePressure(BMP280_HandleTypeDef *bmp,
                                                  float *temperature,
                                                  float *pressure);
float BMP280_CalcAltitude(float pressure_hPa, float seaLevel_hPa);

#endif
