/**
 * @file    mpu6050.c
 */
#include "mpu6050.h"

static HAL_StatusTypeDef write_reg(mpu6050_t *dev, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(dev->hi2c, MPU6050_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             &val, 1, MPU6050_I2C_TIMEOUT);
}

HAL_StatusTypeDef mpu6050_init(mpu6050_t *dev)
{
    HAL_StatusTypeDef st;

    if ((st = write_reg(dev, MPU6050_REG_PWR_MGMT_1, 0x80)) != HAL_OK) return st;   /* device reset */
    HAL_Delay(100);
    if ((st = write_reg(dev, MPU6050_REG_PWR_MGMT_1, 0x01)) != HAL_OK) return st;   /* wake, PLL on gyro X */
    HAL_Delay(10);

    st = HAL_I2C_Mem_Read(dev->hi2c, MPU6050_I2C_ADDR, MPU6050_REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                          &dev->who_am_i, 1, MPU6050_I2C_TIMEOUT);
    if (st != HAL_OK) return st;

    if ((st = write_reg(dev, MPU6050_REG_CONFIG, 0x02)) != HAL_OK) return st;       /* DLPF ~94 Hz */
    if ((st = write_reg(dev, MPU6050_REG_SMPLRT_DIV, 0x04)) != HAL_OK) return st;   /* 200 Hz */
    return write_reg(dev, MPU6050_REG_ACCEL_CONFIG, 0x00);                         /* +-2 g */
}

HAL_StatusTypeDef mpu6050_read_accel_y_mg(mpu6050_t *dev, int16_t *mg)
{
    uint8_t buf[2];
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(dev->hi2c, MPU6050_I2C_ADDR, MPU6050_REG_ACCEL_YOUT_H,
                                            I2C_MEMADD_SIZE_8BIT, buf, 2, MPU6050_I2C_TIMEOUT);
    if (st != HAL_OK) return st;

    int16_t raw = (int16_t)((uint16_t)buf[0] << 8 | buf[1]);
    *mg = (int16_t)(((int32_t)raw * 1000) / MPU6050_LSB_PER_G);
    return HAL_OK;
}
