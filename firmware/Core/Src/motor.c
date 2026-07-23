/**
 * @file motor.c
 * @brief Physical Actuation Layer with Motor Desaturation
 */

#include "motor.h"
#include "main.h"
#include "tim.h"

void Mix_Motors(CommandStruct* cmd, PID_Output* pid, uint16_t* pwm_out) {
    float m[4];
    m[0] = cmd->throttle + pid->pitch + pid->roll + pid->yaw;
    m[1] = cmd->throttle + pid->pitch - pid->roll - pid->yaw;
    m[2] = cmd->throttle - pid->pitch - pid->roll + pid->yaw;
    m[3] = cmd->throttle - pid->pitch + pid->roll - pid->yaw;

    float max = m[0], min = m[0];
    for(int i=1; i<4; i++) {
        if(m[i] > max) max = m[i];
        if(m[i] < min) min = m[i];
    }

    float range = max - min;

    if (range > 1000.0f) {
        // Scale stability to fit 1000us range, centered at requested throttle
        float center = (float)cmd->throttle;
        for(int i=0; i<4; i++) {
            m[i] = ((m[i] - center) * (1000.0f / range)) + center;
        }
    } else {
        // Shift the block to stay within 1000-2000
        float offset = 0;
        if (max > 2000.0f) offset = 2000.0f - max;
        else if (min < 1000.0f) offset = 1000.0f - min;
        for(int i=0; i<4; i++) m[i] += offset;
    }

    for(int i=0; i<4; i++) {
        if(m[i] > 2000) m[i] = 2000;
        if(m[i] < 1000) m[i] = 1000;
        pwm_out[i] = (uint16_t)m[i];
    }
}

void Set_Motor_PWM(uint16_t* pwm_out) {
    // Write directly to Timer 2 Capture Compare Registers
    TIM2->CCR1 = pwm_out[0];
    TIM2->CCR2 = pwm_out[1];
    TIM2->CCR3 = pwm_out[2];
    TIM2->CCR4 = pwm_out[3];
}
