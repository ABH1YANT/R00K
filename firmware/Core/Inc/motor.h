/**
 * @file motor.c/h
 * @brief Physical Actuation Layer
 * @details Responsible for:
 *          1. Quad-X Motor Mixing (converting Pitch/Roll/Yaw/Throttle to 4 motor speeds).
 *          2. PWM Signal Generation (TIM2).
 *          3. Safety Clamping (Ensuring signals never leave the 1000us-2000us range).
 */

#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h" // Needed for CommandStruct and PID_Output definitions

/*
 * Function: Mix_Motors
 * Purpose: Takes the desired throttle and PID corrections and maps them
 *          to the four individual motors using the Quad-X configuration.
 */
void Mix_Motors(CommandStruct* cmd, PID_Output* pid, uint16_t* pwm_out);

/*
 * Function: Set_Motor_PWM
 * Purpose: Clamps the values between 1000-2000us for safety and
 *          writes them directly to the TIM2 registers.
 */
void Set_Motor_PWM(uint16_t* pwm_out);

#endif /* __MOTOR_H */
