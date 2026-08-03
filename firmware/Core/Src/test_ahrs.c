/**
 * @file test_ahrs.c
 * @brief AHRS Diagnostic Producer (Binary for Python + Printf for SWV)
 */

#include "test_ahrs.h"
#include "mpu6050.h"
#include "imu.h"
#include <stdio.h>
#include <math.h>
#include "stm32f4xx_hal.h"

/* --- Configuration --- */
#define STATS_BLOCK_SIZE      400    // 1 second at 400Hz
#define PRINT_INTERVAL_MS     100    // 10Hz for SWV Console
#define JUMP_THRESHOLD_DEG    20.0f  // Detect discontinuous attitude snaps
#define GYRO_GLITCH_RADS      20.0f  // ~1145 deg/s: Detects sensor spikes
#define TIMING_WARN_MS        3.0f   // Warn if loop > 3ms (Expected 2.5ms)

/* --- Private Variables --- */
static AHRS_Diag_Data diag_data;
static EulerAngles prev_angles;
static EulerAngles initial_angles;
static uint8_t is_first_run = 1;

// Block Statistics Accumulators
static float sum_r, sum_p, sum_y;
static float sum_sq_r, sum_sq_p, sum_sq_y;
static uint32_t sample_count = 0;

// Timing Profiling
static uint32_t last_cycle_count = 0;
static uint32_t last_print_tick = 0;

/* --- Private Helpers --- */

/**
 * @brief Initialize DWT for cycle counting.
 */
static void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#ifdef DWT_LAR
    DWT->LAR = 0xC5ACCE55; 
#endif
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
 * @brief Updates block statistics (RMS Noise).
 */
static void UpdateStatistics(const EulerAngles* current) {
    sum_r += current->roll;
    sum_sq_r += (current->roll * current->roll);
    sum_p += current->pitch;
    sum_sq_p += (current->pitch * current->pitch);
    sum_y += current->yaw;
    sum_sq_y += (current->yaw * current->yaw);
    
    if (++sample_count >= STATS_BLOCK_SIZE) {
        float n = (float)sample_count;
        
        // Variance = E[X^2] - (E[X])^2
        diag_data.rms_roll  = sqrtf(fabsf((sum_sq_r / n) - ((sum_r/n) * (sum_r/n))));
        diag_data.rms_pitch = sqrtf(fabsf((sum_sq_p / n) - ((sum_p/n) * (sum_p/n))));
        diag_data.rms_yaw   = sqrtf(fabsf((sum_sq_y / n) - ((sum_y/n) * (sum_y/n))));

        sum_r = sum_sq_r = sum_p = sum_sq_p = sum_y = sum_sq_y = 0.0f;
        sample_count = 0;
    }
}

/**
 * @brief Validates AHRS health and sensor data integrity.
 */
static void CheckForFaults(const EulerAngles* current, float g_mag, float dt_ms) {
    // Reset flags for this iteration (non-sticky for the bitmask)
    diag_data.fault_flags = AHRS_FAULT_NONE;

    // 1. NaN/Inf Check (Math Failure)
    if (isnan(current->roll) || isnan(current->pitch) || isnan(current->yaw) || 
        isinf(current->roll) || isinf(current->pitch) || isinf(current->yaw)) {
        diag_data.fault_flags |= AHRS_FAULT_MATH;
        diag_data.error_count++;
    }

    // 2. Attitude Jump Check (Discontinuity)
    if (fabsf(current->roll - prev_angles.roll) > JUMP_THRESHOLD_DEG ||
        fabsf(current->pitch - prev_angles.pitch) > JUMP_THRESHOLD_DEG) {
        diag_data.fault_flags |= AHRS_FAULT_JUMP;
        diag_data.error_count++;
    }

    // 3. Gyro Glitch Check (Sensor Spike)
    if (g_mag > GYRO_GLITCH_RADS) {
        diag_data.fault_flags |= AHRS_FAULT_GYRO_SPIKE;
        diag_data.error_count++;
    }

    // 4. Timing Warning (Loop Jitter)
    if (dt_ms > TIMING_WARN_MS) {
        diag_data.fault_flags |= AHRS_FAULT_TIMING;
    }

    // 5. IMU Hardware Fault (Communication Failure)
    if (Get_IMU_Fault_Status()) {
        diag_data.fault_flags |= AHRS_FAULT_IMU;
    }
}

/**
 * @brief Formatted output to STM32CubeIDE SWV ITM Console.
 */
static void PrintToSWV(uint32_t now) {
    // Note: ANSI clear screen codes [H [J are removed for better SWV compatibility
    printf("\n--- AHRS SWV DIAGNOSTIC [%lu ms] ---\n", now);
    printf("Roll : %6.2f (Drift: %5.2f) RMS: %0.4f\n", diag_data.roll, diag_data.roll - initial_angles.roll, diag_data.rms_roll);
    printf("Pitch: %6.2f (Drift: %5.2f) RMS: %0.4f\n", diag_data.pitch, diag_data.pitch - initial_angles.pitch, diag_data.rms_pitch);
    printf("Yaw  : %6.2f (Drift: %5.2f) RMS: %0.4f\n", diag_data.yaw, diag_data.yaw - initial_angles.yaw, diag_data.rms_yaw);
    printf("------------------------------------\n");
    printf("Accel Mag: %5.3f g | Gyro Mag: %5.3f r/s\n", diag_data.accel_mag, diag_data.gyro_mag);
    printf("Timing   : Loop %5.1f Hz | AHRS %u us\n", diag_data.loop_freq, diag_data.ahrs_us);
    printf("Errors   : %u | Flags: 0x%02X\n", diag_data.error_count, diag_data.fault_flags);
    printf("------------------------------------\n");
}

/* --- Public API --- */

void Test_AHRS_Init(void) {
    DWT_Init();
    diag_data.error_count = 0;
    diag_data.fault_flags = AHRS_FAULT_NONE;
    is_first_run = 1;
    
    // Reset RMS values
    diag_data.rms_roll = diag_data.rms_pitch = diag_data.rms_yaw = 0.0f;
    
    printf("AHRS Test Initialized. Outputting to SWV and UART.\n");
}

void Test_AHRS_Run(void) {
    float ax, ay, az, gx, gy, gz;
    EulerAngles current_angles;
    uint32_t start_cyc = DWT->CYCCNT;
    uint32_t now = HAL_GetTick();

    // 1. Timing: Calculate Loop Frequency
    float dt_ms = 0.0f;
    if (last_cycle_count != 0) {
        dt_ms = (float)(start_cyc - last_cycle_count) / (SystemCoreClock / 1000.0f);
        if (dt_ms > 0.001f) diag_data.loop_freq = 1000.0f / dt_ms;
    }
    last_cycle_count = start_cyc;

    // 2. Execute Pipeline
    MPU6050_Get_Physics(&ax, &ay, &az, &gx, &gy, &gz);
    
    uint32_t ahrs_start = DWT->CYCCNT;
    Update_AHRS(ax, ay, az, gx, gy, gz, &current_angles);
    // Profile execution time in microseconds
    diag_data.ahrs_us = (uint16_t)((DWT->CYCCNT - ahrs_start) / (SystemCoreClock / 1000000.0f));

    // 3. Populate Basic Data
    diag_data.roll  = current_angles.roll;
    diag_data.pitch = current_angles.pitch;
    diag_data.yaw   = current_angles.yaw;
    diag_data.accel_mag = sqrtf(ax*ax + ay*ay + az*az);
    diag_data.gyro_mag  = sqrtf(gx*gx + gy*gy + gz*gz);

    if (is_first_run) {
        initial_angles = current_angles;
        prev_angles = current_angles;
        is_first_run = 0;
        return;
    }

    // 4. Statistics and Fault Detection
    UpdateStatistics(&current_angles);
    CheckForFaults(&current_angles, diag_data.gyro_mag, dt_ms);

    // 5. SWV Printing (Throttled to 10Hz)
    // Note: Comment this out if loop frequency drops below 400Hz
    if (now - last_print_tick >= PRINT_INTERVAL_MS) {
        PrintToSWV(now);
        last_print_tick = now;
    }

    prev_angles = current_angles;
}

const AHRS_Diag_Data* Get_AHRS_Diag_Data(void) {
    return &diag_data;
}