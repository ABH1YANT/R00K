/**
 * @file mpu6050.h
 * @brief MPU6050 Data Processing Layer Header
 */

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
 * @note This function is non-blocking and relies on the DMA buffer populated by i2c.c
 */
void MPU6050_Get_Physics(float *ax,
                         float *ay,
                         float *az,
                         float *gx,
                         float *gy,
                         float *gz);

/* ===== Status & Fault Management API ===== */

/**
 * @brief Returns 1 if the IMU has been successfully awakened.
 */
uint8_t Is_IMU_Ready(void);

/**
 * @brief Updates the readiness status. Called by i2c.c after successful wakeup.
 */
void Set_IMU_Ready(uint8_t status);

/**
 * @brief Returns 1 if a sensor fault or communication failure is detected.
 */
uint8_t Get_IMU_Fault_Status(void);

/**
 * @brief Sets the fault status. Called by i2c.c if DMA or I2C transactions fail.
 */
void Set_IMU_Fault_Status(uint8_t status);

#endif /* MPU6050_H */