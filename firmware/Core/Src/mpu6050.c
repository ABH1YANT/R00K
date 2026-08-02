/**
 * @file mpu6050.c
 * @brief MPU6050 Data Processing Layer
 * @details This module is responsible for decoding the raw DMA buffer into 
 *          physical units (g and rad/s) and tracking sensor health.
 */

#include "mpu6050.h"

// External buffer populated by I2C DMA in i2c.c
extern uint8_t imu_rx_buffer[14];

static uint8_t imu_ready = 0;
static uint8_t imu_fault = 0;

/**
 * @brief Decodes the 14-byte DMA buffer into physical units.
 * @note Accel range: ±2g (16384 LSB/g)
 * @note Gyro range: ±250°/s (131 LSB/°/s)
 * @param ax, ay, az: Pointers to store acceleration in g
 * @param gx, gy, gz: Pointers to store angular velocity in rad/s
 */
void MPU6050_Get_Physics(float *ax, float *ay, float *az, 
                         float *gx, float *gy, float *gz)
{
    // 1. Reconstruct raw 16-bit signed integers from the DMA buffer
    // Accel Data (Registers 0x3B to 0x40)
    int16_t raw_ax = (int16_t)(imu_rx_buffer[0] << 8 | imu_rx_buffer[1]);
    int16_t raw_ay = (int16_t)(imu_rx_buffer[2] << 8 | imu_rx_buffer[3]);
    int16_t raw_az = (int16_t)(imu_rx_buffer[4] << 8 | imu_rx_buffer[5]);
    
    // Bytes 6-7 are Temperature (ignored)

    // Gyro Data (Registers 0x43 to 0x48)
    int16_t raw_gx = (int16_t)(imu_rx_buffer[8] << 8 | imu_rx_buffer[9]);
    int16_t raw_gy = (int16_t)(imu_rx_buffer[10] << 8 | imu_rx_buffer[11]);
    int16_t raw_gz = (int16_t)(imu_rx_buffer[12] << 8 | imu_rx_buffer[13]);

    // 2. Convert to Physical Units
    // Accel: Convert LSB to g
    *ax = (float)raw_ax / 16384.0f;
    *ay = (float)raw_ay / 16384.0f;
    *az = (float)raw_az / 16384.0f;

    // Gyro: Convert LSB to rad/s (Required for Madgwick AHRS)
    // Formula: (Raw / 131.0) * (PI / 180)
    const float deg_to_rad = 0.0174532925f;
    *gx = ((float)raw_gx / 131.0f) * deg_to_rad;
    *gy = ((float)raw_gy / 131.0f) * deg_to_rad;
    *gz = ((float)raw_gz / 131.0f) * deg_to_rad;

    // 3. Basic Data Integrity Check
    // If the sensor is disconnected, the I2C bus often returns all zeros or all ones.
    if ((*ax == 0.0f && *ay == 0.0f && *az == 0.0f) || 
        (*ax == -1.0f && *ay == -1.0f && *az == -1.0f))
    {
        imu_fault = 1;
    }
    else
    {
        imu_fault = 0;
    }
}

/**
 * @brief Returns the initialization status of the IMU.
 */
uint8_t Is_IMU_Ready(void)
{
    return imu_ready;
}

/**
 * @brief Sets the readiness status of the IMU.
 * Called by i2c.c after a successful Wakeup_MPU6050 sequence.
 */
void Set_IMU_Ready(uint8_t status)
{
    imu_ready = status;
}

/**
 * @brief Returns the current fault status of the IMU.
 */
uint8_t Get_IMU_Fault_Status(void)
{
    return imu_fault;
}

/**
 * @brief Externally sets the IMU fault status.
 * Used by I2C DMA error handlers to signal bus failures.
 */
void Set_IMU_Fault_Status(uint8_t status)
{
    imu_fault = status;
}