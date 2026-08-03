#include "mpu6050.h"
#include <math.h>

extern uint8_t imu_rx_buffer[14];

static uint8_t imu_ready = 0;
static uint8_t imu_fault = 0;

// Calibration offsets
static float gx_offset = 0.0f;
static float gy_offset = 0.0f;
static float gz_offset = 0.0f;

/**
 * @brief Averages 500 samples to find the gyro bias.
 * Drone MUST be perfectly still during this.
 */
void MPU6050_Calibrate(void) {
    float sum_x = 0, sum_y = 0, sum_z = 0;
    float ax, ay, az, gx, gy, gz;

    // Reset offsets for clean reading
    gx_offset = 0; gy_offset = 0; gz_offset = 0;

    for (int i = 0; i < 500; i++) {
        // We call Get_Physics which reads the current DMA buffer
        MPU6050_Get_Physics(&ax, &ay, &az, &gx, &gy, &gz);
        sum_x += gx;
        sum_y += gy;
        sum_z += gz;
        HAL_Delay(2); // Small delay for new samples to arrive in buffer
    }

    gx_offset = sum_x / 500.0f;
    gy_offset = sum_y / 500.0f;
    gz_offset = sum_z / 500.0f;
}

void MPU6050_Get_Physics(float *ax, float *ay, float *az, 
                         float *gx, float *gy, float *gz)
{
    int16_t raw_ax = (int16_t)(imu_rx_buffer[0] << 8 | imu_rx_buffer[1]);
    int16_t raw_ay = (int16_t)(imu_rx_buffer[2] << 8 | imu_rx_buffer[3]);
    int16_t raw_az = (int16_t)(imu_rx_buffer[4] << 8 | imu_rx_buffer[5]);
    
    int16_t raw_gx = (int16_t)(imu_rx_buffer[8] << 8 | imu_rx_buffer[9]);
    int16_t raw_gy = (int16_t)(imu_rx_buffer[10] << 8 | imu_rx_buffer[11]);
    int16_t raw_gz = (int16_t)(imu_rx_buffer[12] << 8 | imu_rx_buffer[13]);

    *ax = (float)raw_ax / 16384.0f;
    *ay = (float)raw_ay / 16384.0f;
    *az = (float)raw_az / 16384.0f;

    const float deg_to_rad = 0.0174532925f;

    // Subtract the calibrated offsets
    *gx = (((float)raw_gx / 131.0f) * deg_to_rad) - gx_offset;
    *gy = (((float)raw_gy / 131.0f) * deg_to_rad) - gy_offset;
    *gz = (((float)raw_gz / 131.0f) * deg_to_rad) - gz_offset;

    if ((*ax == 0.0f && *ay == 0.0f && *az == 0.0f)) {
        imu_fault = 1;
    } else {
        imu_fault = 0;
    }
}

uint8_t Is_IMU_Ready(void) { return imu_ready; }
void Set_IMU_Ready(uint8_t status) { imu_ready = status; }
uint8_t Get_IMU_Fault_Status(void) { return imu_fault; }
void Set_IMU_Fault_Status(uint8_t status) { imu_fault = status; }
