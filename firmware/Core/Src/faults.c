/**
 * @file faults.c
 * @brief System Health & Failsafe Monitoring with Persistence and Escalation Policy
 */

#include "faults.h"
#include "state.h"
#include <math.h>
#include "imu.h"
#include "mpu6050.h"

// Persistence Timers
static uint32_t vbat_kill_timer = 0;
static uint32_t vbat_descent_timer = 0; // New timer for descent persistence
static uint32_t kinematic_kill_timer = 0;

static uint8_t battery_fault = 0;
static uint8_t kinematic_fault = 0;

/**
 * @brief Escalation Policy: ARMED -> DESCENT -> KILL
 * Ensures we never overwrite a severe state (KILL) with a less severe one (DESCENT).
 */
void Check_Battery_Faults(uint16_t vbat) {
    uint32_t now = millis();

    // 1. KILL Logic (10.2V for 2000ms)
    if (vbat <= VBAT_KILL) {
        if (vbat_kill_timer == 0) vbat_kill_timer = now;
        else if (now - vbat_kill_timer >= 2000) {
            // Escalation: Only move to KILL if not already there
            if (CurrentState != STATE_KILL) {
                CurrentState = STATE_KILL;
            }
        }
    } else {
        vbat_kill_timer = 0;
    }

    // 2. DESCENT Logic (10.5V for 500ms)
    if (vbat <= VBAT_DESCENT) {
        if (vbat_descent_timer == 0) vbat_descent_timer = now;
        else if (now - vbat_descent_timer >= 500) {
            battery_fault = 1; 
        }
    } else {
        vbat_descent_timer = 0;
        // Hysteresis: Only clear fault if voltage recovers above 10.8V
        if (vbat > 10800) {
            battery_fault = 0;
        }
    }

    // 3. State Transition (Escalation Only)
    // Only transition to DESCENT if we are currently ARMED
    if (battery_fault && CurrentState == STATE_ARMED) {
        CurrentState = STATE_DESCENT;
    }
}

void Check_Link_Faults(uint32_t last_packet_time_ms) {
    // Trigger descent if no valid packet for 500ms
    if ((millis() - last_packet_time_ms) > 500) {
        // Escalation Only: Only move to DESCENT if currently ARMED
        if (CurrentState == STATE_ARMED) {
            CurrentState = STATE_DESCENT;
        }
    }
}

void Check_Kinematic_Kill(float pitch, float roll) {
    uint32_t now = millis();
    
    // Threshold depends on current flight phase
    float threshold = (CurrentState == STATE_DESCENT) ? 75.0f : 65.0f;

    if (fabsf(pitch) > threshold || fabsf(roll) > threshold) {
        if (kinematic_kill_timer == 0) kinematic_kill_timer = now;
        else if (now - kinematic_kill_timer >= 500) {
            kinematic_fault = 1;
        }
    } else {
        kinematic_kill_timer = 0;
        kinematic_fault = 0;
    }

    // Escalation Only: Only move to KILL if not already there
    if (kinematic_fault && CurrentState != STATE_KILL) {
        CurrentState = STATE_KILL;
    }
}

// Abstraction for the State Machine
uint8_t Has_Active_Faults(void) {
    // Returns true if any system component reports a failure
    return (battery_fault || kinematic_fault || Get_IMU_Fault_Status());
}