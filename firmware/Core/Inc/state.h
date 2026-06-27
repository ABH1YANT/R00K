/**
 * @file state.c/h
 * @brief Flight Logic & Safety State Machine
 * @details Responsible for:
 *          1. Managing transitions between IDLE, ARMED, DESCENT, and KILL.
 *          2. Enforcing arming safety checks (throttle low, arm flag set).
 *          3. Executing the controlled emergency descent ramp (100us/s throttle decay).
 */

#ifndef __STATE_H
#define __STATE_H

#include "main.h"

// Function to be called every 400Hz cycle
void Update_State_Machine(CommandStruct* cmd, uint16_t vbat, uint32_t current_time_ms);

// External reference to the state so other files can read it
extern FlightState_t CurrentState;

#endif
