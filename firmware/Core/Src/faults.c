/**
 * @file faults.c
 * @brief System Health & Failsafe Monitoring with Persistence
 */

#include "faults.h"
#include "state.h"
#include <math.h>
#include "imu.h"
#include "mpu6050.h"
// Persistence Timers
static uint32_t vbat_kill_timer = 0;
static uint32_t kinematic_kill_timer = 0;
static uint8_t battery_fault = 0;
static uint8_t kinematic_fault = 0;

void Check_Battery_Faults(uint16_t vbat) {
    uint32_t now = millis();

    // 1. Kill Logic (10.2V)
    if (vbat <= VBAT_KILL) {
        if (vbat_kill_timer == 0) vbat_kill_timer = now;
        else if (now - vbat_kill_timer >= 2000) CurrentState = STATE_KILL;
    } else {
        vbat_kill_timer = 0;
    }

    // 2. Fault Flag with Hysteresis
    if (vbat <= VBAT_DESCENT) {
        battery_fault = 1; // Trigger at 10.5V
    } else if (vbat > 10800) {
        battery_fault = 0; // Clear only above 10.8V
    }

    // 3. State Transition
    if (battery_fault && CurrentState == STATE_ARMED) {
        CurrentState = STATE_DESCENT;
    }
}

void Check_Link_Faults(uint32_t last_packet_time_ms) {
    // Trigger descent if no valid packet for 500ms
    if ((millis() - last_packet_time_ms) > 500) {
        if (CurrentState == STATE_ARMED) {
            CurrentState = STATE_DESCENT;
        }
    }
}

void Check_Kinematic_Kill(float pitch, float roll) {
    uint32_t now = millis();
    // Increased to 65 degrees for ARMED flight
    float threshold = (CurrentState == STATE_DESCENT) ? 75.0f : 65.0f;

    if (fabsf(pitch) > threshold || fabsf(roll) > threshold) {
        if (kinematic_kill_timer == 0) kinematic_kill_timer = now;
        else if (now - kinematic_kill_timer >= 500) kinematic_fault = 1;
    } else {
        kinematic_kill_timer = 0;
        kinematic_fault = 0;
    }

    if (kinematic_fault) CurrentState = STATE_KILL;
}

// Abstraction for the State Machine
uint8_t Has_Active_Faults(void) {
    // IMU_Fault is provided by Yash's module
    return (battery_fault || kinematic_fault || Get_IMU_Fault_Status());
}
