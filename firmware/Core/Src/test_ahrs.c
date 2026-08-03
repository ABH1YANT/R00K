/**
 * @file test_ahrs.c
 * @brief AHRS Diagnostic Producer (No Printf)
 */

#include "test_ahrs.h"
#include "mpu6050.h"
#include <math.h>
#include "stm32f4xx_hal.h"

/* --- Configuration --- */
#define STATS_BLOCK_SIZE      400    // 1 second block at 400Hz
#define JUMP_THRESHOLD_DEG    20.0f  
#define GYRO_GLITCH_RADS      20.0f  
#define TIMING_WARN_MS        3.0f   // Warn if loop > 3ms (Expected 2.5ms)

/* --- Private Variables --- */
static AHRS_Diag_Data diag_data;
static EulerAngles prev_angles;
static uint8_t is_first_run = 1;

// Block Statistics Accumulators
static float sum_r, sum_p, sum_y;
static float sum_sq_r, sum_sq_p, sum_sq_y;
static uint32_t sample_count = 0;

// Timing Profiling
static uint32_t last_cycle_count = 0;

/* --- Private Helpers --- */

static void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#ifdef DWT_LAR
    DWT->LAR = 0xC5ACCE55; 
#endif
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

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
        diag_data.rms_roll  = sqrtf(fabsf((sum_sq_r / n) - ( (sum_r/n) * (sum_r/n) )));
        diag_data.rms_pitch = sqrtf(fabsf((sum_sq_p / n) - ( (sum_p/n) * (sum_p/n) )));
        diag_data.rms_yaw   = sqrtf(fabsf((sum_sq_y / n) - ( (sum_y/n) * (sum_y/n) )));

        sum_r = sum_sq_r = sum_p = sum_sq_p = sum_y = sum_sq_y = 0.0f;
        sample_count = 0;
    }
}

static void CheckForFaults(const EulerAngles* current, float g_mag, float dt_ms) {
    // Clear non-sticky flags for this iteration
    diag_data.fault_flags = AHRS_FAULT_NONE;

    // 1. NaN/Inf Check
    if (isnan(current->roll) || isnan(current->pitch) || isnan(current->yaw) || 
        isinf(current->roll) || isinf(current->pitch) || isinf(current->yaw)) {
        diag_data.fault_flags |= AHRS_FAULT_MATH;
        diag_data.error_count++;
    }

    // 2. Attitude Jump Check
    if (fabsf(current->roll - prev_angles.roll) > JUMP_THRESHOLD_DEG ||
        fabsf(current->pitch - prev_angles.pitch) > JUMP_THRESHOLD_DEG) {
        diag_data.fault_flags |= AHRS_FAULT_JUMP;
        diag_data.error_count++;
    }

    // 3. Gyro Glitch Check
    if (g_mag > GYRO_GLITCH_RADS) {
        diag_data.fault_flags |= AHRS_FAULT_GYRO_SPIKE;
        diag_data.error_count++;
    }

    // 4. Timing Warning
    if (dt_ms > TIMING_WARN_MS) {
        diag_data.fault_flags |= AHRS_FAULT_TIMING;
    }

    // 5. IMU Hardware Fault
    if (Get_IMU_Fault_Status()) {
        diag_data.fault_flags |= AHRS_FAULT_IMU;
    }
}

/* --- Public API Implementation --- */

void Test_AHRS_Init(void) {
    DWT_Init();
    // Initialize structure
    diag_data.error_count = 0;
    diag_data.fault_flags = AHRS_FAULT_NONE;
    is_first_run = 1;
    
    // Print only critical boot message
    printf("AHRS Diag: DWT Init OK. Telemetry Redirected to UART.\n");
}

void Test_AHRS_Run(void) {
    float ax, ay, az, gx, gy, gz;
    EulerAngles current_angles;
    uint32_t start_cyc = DWT->CYCCNT;

    // 1. Timing: Calculate Loop Delta
    float dt_ms = 0.0f;
    if (last_cycle_count != 0) {
        dt_ms = (float)(start_cyc - last_cycle_count) / (SystemCoreClock / 1000.0f);
        if (dt_ms > 0) diag_data.loop_freq = 1000.0f / dt_ms;
    }
    last_cycle_count = start_cyc;

    // 2. Pipeline Execution
    MPU6050_Get_Physics(&ax, &ay, &az, &gx, &gy, &gz);
    
    uint32_t ahrs_start = DWT->CYCCNT;
    Update_AHRS(ax, ay, az, gx, gy, gz, &current_angles);
    diag_data.ahrs_us = (uint16_t)((DWT->CYCCNT - ahrs_start) / (SystemCoreClock / 1000000.0f));

    // 3. Populate Diagnostic Data
    diag_data.roll  = current_angles.roll;
    diag_data.pitch = current_angles.pitch;
    diag_data.yaw   = current_angles.yaw;
    diag_data.accel_mag = sqrtf(ax*ax + ay*ay + az*az);
    diag_data.gyro_mag  = sqrtf(gx*gx + gy*gy + gz*gz);

    if (is_first_run) {
        prev_angles = current_angles;
        is_first_run = 0;
        return;
    }

    // 4. Statistics and Faults
    UpdateStatistics(&current_angles);
    CheckForFaults(&current_angles, diag_data.gyro_mag, dt_ms);

    prev_angles = current_angles;
}

const AHRS_Diag_Data* Get_AHRS_Diag_Data(void) {
    return &diag_data;
}