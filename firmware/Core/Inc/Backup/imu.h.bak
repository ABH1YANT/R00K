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

#define MADGWICK_BETA 0.1f
#define SAMPLE_FREQ   400.0f

void Update_AHRS(float ax, float ay, float az, float gx, float gy, float gz, EulerAngles* attitude);

#endif
