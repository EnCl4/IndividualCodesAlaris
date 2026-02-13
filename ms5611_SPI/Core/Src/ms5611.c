/*
 * ms5611.c
 *
 *  Created on: Jan 19, 2026
 *      Author: enzoc
 */

#include "ms5611.h"
#include <math.h>

#define MS5611_CMD_RESET        0x1E
#define MS5611_CMD_CONV_D1_4096 0x48
#define MS5611_CMD_CONV_D2_4096 0x58
#define MS5611_CMD_ADC_READ     0x00
#define MS5611_CMD_PROM_READ    0xA0

static SPI_HandleTypeDef *ms_hspi;
static GPIO_TypeDef *ms_cs_port;
static uint16_t ms_cs_pin;

static void MS5611_CS_Low(void)  { HAL_GPIO_WritePin(ms_cs_port, ms_cs_pin, GPIO_PIN_RESET); }
static void MS5611_CS_High(void) { HAL_GPIO_WritePin(ms_cs_port, ms_cs_pin, GPIO_PIN_SET); }

static HAL_StatusTypeDef MS5611_WriteCmd(uint8_t cmd)
{
    MS5611_CS_Low();
    HAL_StatusTypeDef ret = HAL_SPI_Transmit(ms_hspi, &cmd, 1, HAL_MAX_DELAY);
    MS5611_CS_High();
    return ret;
}

static HAL_StatusTypeDef MS5611_ReadADC(uint32_t *value)
{
    uint8_t cmd = MS5611_CMD_ADC_READ;
    uint8_t rx[3];

    MS5611_CS_Low();
    HAL_SPI_Transmit(ms_hspi, &cmd, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(ms_hspi, rx, 3, HAL_MAX_DELAY);
    MS5611_CS_High();

    *value = ((uint32_t)rx[0] << 16) | ((uint32_t)rx[1] << 8) | rx[2];
    return HAL_OK;
}

HAL_StatusTypeDef MS5611_Init(SPI_HandleTypeDef *hspi,
                              GPIO_TypeDef *CS_Port,
                              uint16_t CS_Pin,
                              MS5611_HandleTypeDef *dev)
{
    ms_hspi    = hspi;
    ms_cs_port = CS_Port;
    ms_cs_pin  = CS_Pin;

    HAL_Delay(10);
    MS5611_WriteCmd(MS5611_CMD_RESET);
    HAL_Delay(5);

    // Read PROM C1..C6
    for (uint8_t i = 1; i <= 6; i++) {
        uint8_t cmd = MS5611_CMD_PROM_READ + (i * 2);
        uint8_t rx[2];

        MS5611_CS_Low();
        HAL_SPI_Transmit(ms_hspi, &cmd, 1, HAL_MAX_DELAY);
        HAL_SPI_Receive(ms_hspi, rx, 2, HAL_MAX_DELAY);
        MS5611_CS_High();

        dev->C[i] = ((uint16_t)rx[0] << 8) | rx[1];
    }

    return HAL_OK;
}

HAL_StatusTypeDef MS5611_Read(MS5611_HandleTypeDef *dev)
{
    // ---- D1 Pressure ----
    MS5611_WriteCmd(MS5611_CMD_CONV_D1_4096);
    HAL_Delay(1);
    MS5611_ReadADC(&dev->D1);

    // ---- D2 Temperature ----
    MS5611_WriteCmd(MS5611_CMD_CONV_D2_4096);
    HAL_Delay(1);
    MS5611_ReadADC(&dev->D2);

    // ---- First-order compensation (datasheet exact) ----
    int64_t dT   = (int64_t)dev->D2 - ((int64_t)dev->C[5] << 8);

    int64_t OFF  = ((int64_t)dev->C[2] << 16) +
                   ((dT * (int64_t)dev->C[4]) >> 7);

    int64_t SENS = ((int64_t)dev->C[1] << 15) +
                   ((dT * (int64_t)dev->C[3]) >> 8);

    dev->TEMP = 2000 + ((dT * (int64_t)dev->C[6]) >> 23);

    dev->P = (int32_t)(((((int64_t)dev->D1 * SENS) >> 21) - OFF) >> 15);

    return HAL_OK;
}
float MS5611_GetTemperatureC(MS5611_HandleTypeDef *dev)
{
    return dev->TEMP / 100.0f;
}

float MS5611_GetPressurePa(MS5611_HandleTypeDef *dev)
{
    return (float)dev->P;
}

float MS5611_GetAltitudeM(MS5611_HandleTypeDef *dev, float seaLevelPa)
{
    float p = (float)dev->P;
    return 44330.0f * (1.0f - powf(p / seaLevelPa, 0.1903f));
}
