/**
 * @file test_ahrs.h
 * @brief AHRS Diagnostic Module for Binary Telemetry Streaming
 */

#ifndef TEST_AHRS_H
#define TEST_AHRS_H

#include <stdint.h>
#include "imu.h"

/* --- AHRS Fault Flags Bitmask --- */
#define AHRS_FAULT_NONE         0x00
#define AHRS_FAULT_MATH         (1 << 0)  // NaN or Inf detected
#define AHRS_FAULT_JUMP         (1 << 1)  // Attitude jump > threshold
#define AHRS_FAULT_GYRO_SPIKE   (1 << 2)  // Gyro magnitude > threshold
#define AHRS_FAULT_IMU          (1 << 3)  // Hardware/Communication failure
#define AHRS_FAULT_TIMING       (1 << 4)  // Loop period jitter/violation
#define AHRS_FAULT_QUAT         (1 << 5)  // Quaternion normalization error

/**
 * @brief Structure containing all diagnostic data for telemetry streaming.
 * Total size: 44 bytes (assuming 4-byte floats and 2-byte uints)
 */
typedef struct {
    float roll;
    float pitch;
    float yaw;
    float accel_mag;
    float gyro_mag;
    float loop_freq;
    float rms_roll;
    float rms_pitch;
    float rms_yaw;
    uint16_t ahrs_us;
    uint16_t error_count;
    uint8_t fault_flags;
} AHRS_Diag_Data;

/* --- Public API --- */

/**
 * @brief Initializes DWT timers and resets diagnostic statistics.
 */
void Test_AHRS_Init(void);

/**
 * @brief Executes the AHRS pipeline and updates internal diagnostics.
 * @note  Should be called at 400Hz.
 */
void Test_AHRS_Run(void);

/**
 * @brief Provides a read-only pointer to the latest diagnostic data.
 * @return const AHRS_Diag_Data* Pointer to the internal data structure.
 */
const AHRS_Diag_Data* Get_AHRS_Diag_Data(void);

#endif /* TEST_AHRS_H */