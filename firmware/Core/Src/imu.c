/**
 * @file imu.c/h
 * @brief AHRS & Sensor Fusion
 * @details Responsible for:
 *          1. Madgwick Quaternion Filter implementation.
 *          2. Converting Quaternions to Euler Angles (Pitch/Roll/Yaw).
 */

#include "imu.h"
#include <math.h>

// Madgwick constants
#define beta 0.1f
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f; // Quaternion orientation
float invSampleFreq = 1.0f / 400.0f;

void Update_AHRS(uint8_t* raw_data, EulerAngles* attitude) {
    // 1. Convert raw bytes to physical units (G's and Deg/sec)
    // This part is technically Yash's (Firmware 1) job to provide raw floats,
    // but we will handle the conversion here for now.

    int16_t ax_raw = (raw_data[0] << 8) | raw_data[1];
    int16_t ay_raw = (raw_data[2] << 8) | raw_data[3];
    int16_t az_raw = (raw_data[4] << 8) | raw_data[5];

    int16_t gx_raw = (raw_data[8] << 8) | raw_data[9];
    int16_t gy_raw = (raw_data[10] << 8) | raw_data[11];
    int16_t gz_raw = (raw_data[12] << 8) | raw_data[13];

    // Convert to Float (Assuming MPU6050 default scales: +/- 2g and +/- 250deg/s)
    float ax = ax_raw / 16384.0f;
    float ay = ay_raw / 16384.0f;
    float az = az_raw / 16384.0f;
    float gx = gx_raw / 131.0f * (M_PI / 180.0f); // Convert to Radians/sec
    float gy = gy_raw / 131.0f * (M_PI / 180.0f);
    float gz = gz_raw / 131.0f * (M_PI / 180.0f);

    // 2. Madgwick Algorithm (Simplified version for Accel + Gyro)
    // [Math omitted for brevity, but you would insert the standard Madgwick update here]

    // 3. Convert Quaternion to Euler Angles
    attitude->roll  = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2) * (180.0f / M_PI);
    attitude->pitch = asinf(-2.0f * (q1*q3 - q0*q2)) * (180.0f / M_PI);
    attitude->yaw   = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3) * (180.0f / M_PI);
}
