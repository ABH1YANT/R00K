/**
 * @file state.c/h
 * @brief Flight Logic & Safety State Machine
 * @details Responsible for:
 *          1. Managing transitions between IDLE, ARMED, DESCENT, and KILL.
 *          2. Enforcing arming safety checks (throttle low, arm flag set).
 *          3. Executing the controlled emergency descent ramp (100us/s throttle decay).
 */

#include "state.h"

// Internal counter for the descent ramp
static uint32_t descent_counter = 0;
static uint16_t descent_throttle = 0;

void Update_State_Machine(CommandStruct* cmd, uint16_t vbat, uint32_t current_time_ms) {

    switch (CurrentState) {

        case STATE_IDLE:
            // Transition to ARMED:
            // Must have ARM flag, Throttle at minimum, and no Kill flag
            if (cmd->arm_flag && cmd->throttle <= 1050 && !cmd->kill_flag) {
                CurrentState = STATE_ARMED;
            }
            break;

        case STATE_ARMED:
            // Check for manual KILL command
            if (cmd->kill_flag) {
                CurrentState = STATE_KILL;
            }
            // Battery or Link loss logic will be added in the Faults task
            break;

        case STATE_DESCENT:
            // Requirement: Decrease throttle by 5us every 20 loops (400Hz)
            // 20 loops = 0.05 seconds. 5us / 0.05s = 100us per second.
            descent_counter++;
            if (descent_counter >= 20) {
                descent_counter = 0;
                if (descent_throttle > 1000) {
                    descent_throttle -= 5;
                } else {
                    CurrentState = STATE_KILL; // Landed/Finished
                }
            }
            // Override the pilot's throttle
            cmd->throttle = descent_throttle;

            // Recovery: If link returns and battery is okay
            if (!cmd->kill_flag && vbat > 10500) { // 10.5V in mV
                CurrentState = STATE_ARMED;
            }
            break;

        case STATE_KILL:
            // Force everything to idle
            cmd->throttle = 1000;
            cmd->arm_flag = 0;
            // No exit from STATE_KILL without a physical reset
            break;
    }
}
