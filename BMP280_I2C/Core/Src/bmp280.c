/*
 * bmp280.c
 *
 *  Created on: Jan 19, 2026
 *      Author: enzoc
 */

#include "bmp280.h"
#include <math.h>

/* Low-level I2C helpers */
static HAL_StatusTypeDef bmp280_read(BMP280_HandleTypeDef *bmp,
                                     uint8_t reg,
                                     uint8_t *buf,
                                     uint16_t len)
{
    return HAL_I2C_Mem_Read(bmp->hi2c,
                            BMP280_I2C_ADDR,
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            buf,
                            len,
                            HAL_MAX_DELAY);
}

static HAL_StatusTypeDef bmp280_write(BMP280_HandleTypeDef *bmp,
                                      uint8_t reg,
                                      uint8_t data)
{
    return HAL_I2C_Mem_Write(bmp->hi2c,
                             BMP280_I2C_ADDR,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &data,
                             1,
                             HAL_MAX_DELAY);
}

/* Read calibration coefficients from sensor */
static HAL_StatusTypeDef bmp280_read_calib(BMP280_HandleTypeDef *bmp)
{
    uint8_t buf[24];

    if (bmp280_read(bmp, 0x88, buf, 24) != HAL_OK)
        return HAL_ERROR;

    bmp->calib.dig_T1 = (uint16_t)(buf[1] << 8 | buf[0]);
    bmp->calib.dig_T2 = (int16_t) (buf[3] << 8 | buf[2]);
    bmp->calib.dig_T3 = (int16_t) (buf[5] << 8 | buf[4]);

    bmp->calib.dig_P1 = (uint16_t)(buf[7] << 8 | buf[6]);
    bmp->calib.dig_P2 = (int16_t) (buf[9] << 8 | buf[8]);
    bmp->calib.dig_P3 = (int16_t) (buf[11] << 8 | buf[10]);
    bmp->calib.dig_P4 = (int16_t) (buf[13] << 8 | buf[12]);
    bmp->calib.dig_P5 = (int16_t) (buf[15] << 8 | buf[14]);
    bmp->calib.dig_P6 = (int16_t) (buf[17] << 8 | buf[16]);
    bmp->calib.dig_P7 = (int16_t) (buf[19] << 8 | buf[18]);
    bmp->calib.dig_P8 = (int16_t) (buf[21] << 8 | buf[20]);
    bmp->calib.dig_P9 = (int16_t) (buf[23] << 8 | buf[22]);

    return HAL_OK;
}

HAL_StatusTypeDef BMP280_Init(BMP280_HandleTypeDef *bmp,
                              I2C_HandleTypeDef *hi2c)
{
    bmp->hi2c = hi2c;

    uint8_t id;
    if (bmp280_read(bmp, BMP280_REG_ID, &id, 1) != HAL_OK)
        return HAL_ERROR;

    if (id != 0x58)  // BMP280 chip ID
        return HAL_ERROR;

    /* Soft reset */
    bmp280_write(bmp, BMP280_REG_RESET, 0xB6);
    HAL_Delay(100);

    if (bmp280_read_calib(bmp) != HAL_OK)
        return HAL_ERROR;

    /*
     * ctrl_meas:
     * osrs_t = x2 (010)
     * osrs_p = x16 (101)
     * mode   = normal (11)
     * 0b010_101_11 = 0x57
     */
    bmp280_write(bmp, BMP280_REG_CTRL_MEAS, 0x57);

    /*
     * config:
     * t_sb = 1000 ms (101)
     * filter = 16 (100)
     * 0b101_100_00 = 0xB0
     */
    bmp280_write(bmp, BMP280_REG_CONFIG, 0xB0);

    return HAL_OK;
}

HAL_StatusTypeDef BMP280_ReadTemperaturePressure(BMP280_HandleTypeDef *bmp,
                                                  float *temperature,
                                                  float *pressure)
{
    uint8_t buf[6];

    if (bmp280_read(bmp, BMP280_REG_PRESS_MSB, buf, 6) != HAL_OK)
        return HAL_ERROR;

    int32_t adc_P = (int32_t)(buf[0] << 12 | buf[1] << 4 | (buf[2] >> 4));
    int32_t adc_T = (int32_t)(buf[3] << 12 | buf[4] << 4 | (buf[5] >> 4));

    /* Temperature compensation (datasheet) */
    int32_t var1, var2;
    var1 = ((((adc_T >> 3) - ((int32_t)bmp->calib.dig_T1 << 1))) *
            ((int32_t)bmp->calib.dig_T2)) >> 11;

    var2 = (((((adc_T >> 4) - ((int32_t)bmp->calib.dig_T1)) *
              ((adc_T >> 4) - ((int32_t)bmp->calib.dig_T1))) >> 12) *
            ((int32_t)bmp->calib.dig_T3)) >> 14;

    bmp->t_fine = var1 + var2;
    float T = (bmp->t_fine * 5 + 128) >> 8;
    *temperature = T / 100.0f;

    /* Pressure compensation (datasheet) */
    int64_t var1p, var2p, p;
    var1p = ((int64_t)bmp->t_fine) - 128000;
    var2p = var1p * var1p * (int64_t)bmp->calib.dig_P6;
    var2p = var2p + ((var1p * (int64_t)bmp->calib.dig_P5) << 17);
    var2p = var2p + (((int64_t)bmp->calib.dig_P4) << 35);
    var1p = ((var1p * var1p * (int64_t)bmp->calib.dig_P3) >> 8) +
            ((var1p * (int64_t)bmp->calib.dig_P2) << 12);
    var1p = (((((int64_t)1) << 47) + var1p)) *
            ((int64_t)bmp->calib.dig_P1) >> 33;

    if (var1p == 0)
        return HAL_ERROR;

    p = 1048576 - adc_P;
    p = (((p << 31) - var2p) * 3125) / var1p;
    var1p = (((int64_t)bmp->calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2p = (((int64_t)bmp->calib.dig_P8) * p) >> 19;

    p = ((p + var1p + var2p) >> 8) +
        (((int64_t)bmp->calib.dig_P7) << 4);

    *pressure = (float)p / 256.0f / 100.0f; // hPa

    return HAL_OK;
}

float BMP280_CalcAltitude(float pressure_hPa, float seaLevel_hPa)
{
    return 44330.0f *
           (1.0f - powf(pressure_hPa / seaLevel_hPa, 0.1903f));
}
