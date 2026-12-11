/**
 * @file    mpu6050.h
 * @brief   Minimal MPU6050 accelerometer driver (I2C, STM32 HAL).
 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include "main.h"

#define MPU6050_I2C_ADDR        (0x68U << 1)
#define MPU6050_WHO_AM_I_VALUE  0x68U
#define MPU6050_LSB_PER_G       16384    /* +-2 g full scale */
#define MPU6050_I2C_TIMEOUT     10U

#define MPU6050_REG_SMPLRT_DIV    0x19U
#define MPU6050_REG_CONFIG        0x1AU
#define MPU6050_REG_ACCEL_CONFIG  0x1CU
#define MPU6050_REG_ACCEL_YOUT_H  0x3DU
#define MPU6050_REG_PWR_MGMT_1    0x6BU
#define MPU6050_REG_WHO_AM_I      0x75U

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t            who_am_i;
} mpu6050_t;

HAL_StatusTypeDef mpu6050_init(mpu6050_t *dev);
HAL_StatusTypeDef mpu6050_read_accel_y_mg(mpu6050_t *dev, int16_t *mg);

#endif /* MPU6050_H */
