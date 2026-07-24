#include "mpu6050.h"
#include <math.h> // NEW: Needed for trigonometry filters
#include <stdio.h>

// Flight tracking variables
float gyro_offset[3] = {0.0f, 0.0f, 0.0f}; // Holds the drift correction
float current_roll = 0.0f;
float current_pitch = 0.0f;
uint32_t last_time = 0; // For tracking exact milliseconds
extern I2C_HandleTypeDef hi2c1;

static uint8_t imu_ready = 0;
static uint8_t imu_fault = 0;
uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t data = 0x00;

    if (HAL_I2C_Mem_Write(hi2c,
                          MPU6050_ADDR,
                          PWR_MGMT_1_REG,
                          1,
                          &data,
                          1,
                          100) == HAL_OK)
    {
        imu_ready = 1;
        imu_fault = 0;
        return 1;
    }

    imu_ready = 0;
    imu_fault = 1;
    return 0;
}

uint8_t MPU6050_Read_Accel(I2C_HandleTypeDef *hi2c, float *accel_data) {
    uint8_t rec_data[6];
    int16_t raw_data[3];
    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, rec_data, 6, 100) != HAL_OK) return 0;

    raw_data[0] = (int16_t)(rec_data[0] << 8 | rec_data[1]);
    raw_data[1] = (int16_t)(rec_data[2] << 8 | rec_data[3]);
    raw_data[2] = (int16_t)(rec_data[4] << 8 | rec_data[5]);

    accel_data[0] = raw_data[0] / 16384.0f;
    accel_data[1] = raw_data[1] / 16384.0f;
    accel_data[2] = raw_data[2] / 16384.0f;
    return 1;
}

uint8_t MPU6050_Read_Gyro(I2C_HandleTypeDef *hi2c, float *gyro_data) {
    uint8_t rec_data[6];
    int16_t raw_data[3];
    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, GYRO_XOUT_H_REG, 1, rec_data, 6, 100) != HAL_OK) return 0;

    raw_data[0] = (int16_t)(rec_data[0] << 8 | rec_data[1]);
    raw_data[1] = (int16_t)(rec_data[2] << 8 | rec_data[3]);
    raw_data[2] = (int16_t)(rec_data[4] << 8 | rec_data[5]);

    gyro_data[0] = raw_data[0] / 131.0f;
    gyro_data[1] = raw_data[1] / 131.0f;
    gyro_data[2] = raw_data[2] / 131.0f;
    return 1;
}

// --- NEW: CALIBRATION ROUTINE ---
void MPU6050_Calibrate_Gyro(I2C_HandleTypeDef *hi2c) {
    float temp_gyro[3];
    printf("CALIBRATING GYRO. DO NOT MOVE THE DRONE!\r\n");

    // Take 500 readings and average them to find the hardware error
    for (int i = 0; i < 500; i++) {
        MPU6050_Read_Gyro(hi2c, temp_gyro);
        gyro_offset[0] += temp_gyro[0];
        gyro_offset[1] += temp_gyro[1];
        gyro_offset[2] += temp_gyro[2];
        HAL_Delay(3);
    }
    gyro_offset[0] /= 500.0f;
    gyro_offset[1] /= 500.0f;
    gyro_offset[2] /= 500.0f;

    printf("Calibration Complete! Drift offsets: X:%.2f Y:%.2f Z:%.2f\r\n", gyro_offset[0], gyro_offset[1], gyro_offset[2]);
    last_time = HAL_GetTick(); // Start the timer
}

// --- NEW: COMPLEMENTARY FILTER (VIBRATION KILLER) ---
uint8_t MPU6050_Compute_Angles(I2C_HandleTypeDef *hi2c, float *roll, float *pitch) {
    float accel[3], gyro[3];

    // Read both sensors safely
    if (MPU6050_Read_Accel(hi2c, accel) == 0 || MPU6050_Read_Gyro(hi2c, gyro) == 0) {
        return 0; // Wire wiggled! Return failure.
    }

    // 1. Calculate precise time passed since last read (dt)
    uint32_t current_time = HAL_GetTick();
    float dt = (current_time - last_time) / 1000.0f; // Convert ms to seconds
    last_time = current_time;

    // 2. Remove the Gyro Drift Error
    gyro[0] -= gyro_offset[0];
    gyro[1] -= gyro_offset[1];

    // 3. Calculate raw angles from Accelerometer (Trigonometry)
    float accel_roll = atan2(accel[1], accel[2]) * 57.2957795f;
    float accel_pitch = atan2(-accel[0], sqrt(accel[1]*accel[1] + accel[2]*accel[2])) * 57.2957795f;

    // 4. THE COMPLEMENTARY FILTER (98% Gyro, 2% Accel)
    // This perfectly kills vibration noise while keeping exact orientation!
    current_roll = 0.98f * (current_roll + gyro[0] * dt) + 0.02f * accel_roll;
    current_pitch = 0.98f * (current_pitch + gyro[1] * dt) + 0.02f * accel_pitch;

    *roll = current_roll;
    *pitch = current_pitch;

    return 1; // Success!
}
void MPU6050_Get_Physics(float *ax,
                         float *ay,
                         float *az,
                         float *gx,
                         float *gy,
                         float *gz)
{
    float accel[3];
    float gyro[3];

    if (MPU6050_Read_Accel(&hi2c1, accel) &&
        MPU6050_Read_Gyro(&hi2c1, gyro))
    {
        *ax = accel[0];
        *ay = accel[1];
        *az = accel[2];

        *gx = gyro[0];
        *gy = gyro[1];
        *gz = gyro[2];

        imu_fault = 0;
    }
    else
    {
        imu_fault = 1;

        *ax = *ay = *az = 0.0f;
        *gx = *gy = *gz = 0.0f;
    }
}

uint8_t Is_IMU_Ready(void)
{
    return imu_ready;
}

uint8_t Get_IMU_Fault_Status(void)
{
    return imu_fault;
}