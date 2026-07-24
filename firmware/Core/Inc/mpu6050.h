#ifndef MPU6050_H
#define MPU6050_H

#include "main.h"

#define MPU6050_ADDR        0xD0
#define PWR_MGMT_1_REG      0x6B
#define ACCEL_XOUT_H_REG    0x3B
#define GYRO_XOUT_H_REG     0x43

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c);
uint8_t MPU6050_Read_Accel(I2C_HandleTypeDef *hi2c, float *accel_data);
uint8_t MPU6050_Read_Gyro(I2C_HandleTypeDef *hi2c, float *gyro_data);

void MPU6050_Calibrate_Gyro(I2C_HandleTypeDef *hi2c);
uint8_t MPU6050_Compute_Angles(I2C_HandleTypeDef *hi2c, float *roll, float *pitch);

/* ===== Wrapper API expected by the flight controller ===== */

void MPU6050_Get_Physics(float *ax,
                         float *ay,
                         float *az,
                         float *gx,
                         float *gy,
                         float *gz);

uint8_t Is_IMU_Ready(void);

uint8_t Get_IMU_Fault_Status(void);

#endif  