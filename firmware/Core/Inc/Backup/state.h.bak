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

// Function prototypes
void Update_State_Machine(CommandStruct* cmd, uint16_t vbat, uint32_t current_time_ms);
uint16_t Compute_Descent_PWM(uint16_t vbat);

// External flags (Firmware 1 will set these)
extern uint8_t IMU_READY;
extern uint32_t FAULT_FLAGS;
extern FlightState_t CurrentState;

#endif
