/**
 * @file faults.c/h
 * @brief System Health & Failsafe Monitoring
 * @details Responsible for:
 *          1. Battery Voltage Watchdog (Warning -> Descent -> Kill).
 *          2. Communication Link Watchdog (Triggers Descent if tether link is lost > 500ms).
 *          3. Kinematic Safety (Kill switch if drone tilts > 45 degrees).
 */

#include "faults.h"
#include "state.h"

void Check_Battery_Faults(uint16_t vbat) {
    // Battery <= 10.2V for > 2 seconds is handled by the state machine logic,
    // but we trigger the state change here.
    if (vbat <= VBAT_KILL) {
        CurrentState = STATE_KILL;
    } else if (vbat <= VBAT_DESCENT) {
        if (CurrentState == STATE_ARMED) {
            CurrentState = STATE_DESCENT;
        }
    }
}

void Check_Link_Faults(uint32_t last_packet_time_ms) {
    uint32_t current_time = HAL_GetTick();

    // If no valid packet for 500ms
    if ((current_time - last_packet_time_ms) > 500) {
        if (CurrentState == STATE_ARMED) {
            CurrentState = STATE_DESCENT;
        }
    }
}

void Check_Kinematic_Kill(float pitch, float roll) {
    // 45 degree threshold for ARMED flight
    if (CurrentState == STATE_ARMED) {
        if (pitch > 45.0f || pitch < -45.0f || roll > 45.0f || roll < -45.0f) {
            CurrentState = STATE_KILL;
        }
    }

    // 75 degree threshold for DESCENT (allows for tether swings)
    if (CurrentState == STATE_DESCENT) {
        if (pitch > 75.0f || pitch < -75.0f || roll > 75.0f || roll < -75.0f) {
            CurrentState = STATE_KILL;
        }
    }
}
