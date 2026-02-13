/*
 * ms5611.c
 *
 *  Created on: Jan 19, 2026
 *      Author: enzoc
 */

#include "ms5611.h"
#include <math.h>

static HAL_StatusTypeDef MS5611_Reset(I2C_HandleTypeDef *hi2c)
{
    uint8_t cmd = MS5611_RESET;
    return HAL_I2C_Master_Transmit(hi2c, MS5611_ADDR, &cmd, 1, HAL_MAX_DELAY);
}

static HAL_StatusTypeDef MS5611_ReadPROM(I2C_HandleTypeDef *hi2c, MS5611_HandleTypeDef *ms)
{
    uint8_t cmd;
    uint8_t rx[2];

    for (uint8_t i = 0; i < 7; i++)
    {
        cmd = MS5611_PROM_READ + (i * 2);
        HAL_I2C_Master_Transmit(hi2c, MS5611_ADDR, &cmd, 1, HAL_MAX_DELAY);
        HAL_I2C_Master_Receive(hi2c, MS5611_ADDR, rx, 2, HAL_MAX_DELAY);
        ms->C[i] = (rx[0] << 8) | rx[1];
    }

    return HAL_OK;
}

static HAL_StatusTypeDef MS5611_ReadADC(I2C_HandleTypeDef *hi2c, uint32_t *adc)
{
    uint8_t cmd = MS5611_ADC_READ;
    uint8_t rx[3];

    HAL_I2C_Master_Transmit(hi2c, MS5611_ADDR, &cmd, 1, HAL_MAX_DELAY);
    HAL_I2C_Master_Receive(hi2c, MS5611_ADDR, rx, 3, HAL_MAX_DELAY);

    *adc = ((uint32_t)rx[0] << 16) | ((uint32_t)rx[1] << 8) | rx[2];
    return HAL_OK;
}

HAL_StatusTypeDef MS5611_Init(I2C_HandleTypeDef *hi2c, MS5611_HandleTypeDef *ms)
{
    HAL_Delay(10);
    MS5611_Reset(hi2c);
    HAL_Delay(5);
    return MS5611_ReadPROM(hi2c, ms);
}

HAL_StatusTypeDef MS5611_Read(I2C_HandleTypeDef *hi2c, MS5611_HandleTypeDef *ms)
{
    uint8_t cmd;
    int32_t dT;
    int64_t OFF, SENS;

    /* ---- D1: Pressure ---- */
    cmd = MS5611_CONV_D1_4096;
    HAL_I2C_Master_Transmit(hi2c, MS5611_ADDR, &cmd, 1, HAL_MAX_DELAY);
//    for (int i = 0; i < 10000; i++){
//        	while(1);
//        }
    HAL_Delay(8);
    MS5611_ReadADC(hi2c, &ms->D1);

    /* ---- D2: Temperature ---- */
//    cmd = MS5611_CONV_D2_256;
//    HAL_I2C_Master_Transmit(hi2c, MS5611_ADDR, &cmd, 1, HAL_MAX_DELAY);
////    for (int i = 0; i < 10000; i++){
////    	while(1);
////    }
//    HAL_Delay(1);
//    MS5611_ReadADC(hi2c, &ms->D2);
    //printf(">D2:%lu\n", ms->D2);
    /* ---- Compensation (datasheet) ---- */
    //dT = ms->D2 - ((int32_t)ms->C[5] << 8);
    //printf(">DT:%lu\n", dT);
    //ms->TEMP = 2000 + ((int64_t)dT * ms->C[6]) / (1LL << 23);
dT = 190000;
    OFF  = ((int64_t)ms->C[2] << 16) + ((int64_t)ms->C[4] * dT) / (1LL << 7);
    SENS = ((int64_t)ms->C[1] << 15) + ((int64_t)ms->C[3] * dT) / (1LL << 8);

    ms->P = (((ms->D1 * SENS) / (1LL << 21) - OFF) / (1LL << 15));

    return HAL_OK;
}

float MS5611_GetTemperature(MS5611_HandleTypeDef *ms)
{
    return ms->TEMP / 100.0f;
}

float MS5611_GetPressure(MS5611_HandleTypeDef *ms)
{
    return (float)ms->P;
}

float MS5611_GetAltitude(float pressure_pa)
{
    const float p0 = 101325.0f;
    return 44330.0f * (1.0f - powf(pressure_pa / p0, 0.1903f));
}
