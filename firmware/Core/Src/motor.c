/**
 * @file motor.c/h
 * @brief Physical Actuation Layer
 * @details Responsible for:
 *          1. Quad-X Motor Mixing (converting Pitch/Roll/Yaw/Throttle to 4 motor speeds).
 *          2. PWM Signal Generation (TIM2).
 *          3. Safety Clamping (Ensuring signals never leave the 1000us-2000us range).
 */

#include "motor.h"
#include "main.h"
#include "tim.h" // Created by CubeMX

void Mix_Motors(CommandStruct* cmd, PID_Output* pid, uint16_t* pwm_out) {
    // Quad-X Mixing Logic
    // M1: Front Left (CW), M2: Front Right (CCW), M3: Rear Right (CW), M4: Rear Left (CCW)

    pwm_out[0] = cmd->throttle + pid->m1 + pid->m2 + pid->m3; // Simplified for now
    pwm_out[1] = cmd->throttle + pid->m1 - pid->m2 - pid->m3;
    pwm_out[2] = cmd->throttle - pid->m1 - pid->m2 + pid->m3;
    pwm_out[3] = cmd->throttle - pid->m1 + pid->m2 - pid->m3;
}

void Set_Motor_PWM(uint16_t* pwm_out) {
    for(int i=0; i<4; i++) {
        // Hard Clamp 1000-2000us
        if (pwm_out[i] < 1000) pwm_out[i] = 1000;
        if (pwm_out[i] > 2000) pwm_out[i] = 2000;
    }

    // Write to Timer Registers (TIM2)
    TIM2->CCR1 = pwm_out[0];
    TIM2->CCR2 = pwm_out[1];
    TIM2->CCR3 = pwm_out[2];
    TIM2->CCR4 = pwm_out[3];
}
