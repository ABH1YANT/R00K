/**
 * @file imu.c/h
 * @brief AHRS & Sensor Fusion
 * @details Responsible for:
 *          1. Madgwick Quaternion Filter implementation.
 *          2. Converting Quaternions to Euler Angles (Pitch/Roll/Yaw).
 */

#ifndef __IMU_H
#define __IMU_H

#include "main.h"

// Function to update the orientation estimate
// raw_data: 14 bytes from MPU6050 (Accel X,Y,Z, Temp, Gyro X,Y,Z)
void Update_AHRS(uint8_t* raw_data, EulerAngles* attitude);

#endif
