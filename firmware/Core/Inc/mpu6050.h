#ifndef MPU6050_H
#define MPU6050_H

#include "main.h"

/* ===== MPU6050 Register Map & Constants ===== */
#define MPU6050_ADDR        0xD0
#define PWR_MGMT_1_REG      0x6B
#define ACCEL_XOUT_H_REG    0x3B
#define GYRO_XOUT_H_REG     0x43

/* ===== Core Data Acquisition API ===== */

/**
 * @brief Decodes the raw 14-byte DMA buffer into physical units (g and rad/s).
 */
void MPU6050_Get_Physics(float *ax, float *ay, float *az,
                         float *gx, float *gy, float *gz);

/**
 * @brief Averages gyro samples to remove stationary bias.
 */
void MPU6050_Calibrate(void);

/* ===== Status & Fault Management API ===== */

uint8_t Is_IMU_Ready(void);
void    Set_IMU_Ready(uint8_t status);
uint8_t Get_IMU_Fault_Status(void);
void    Set_IMU_Fault_Status(uint8_t status);

#endif /* MPU6050_H */
