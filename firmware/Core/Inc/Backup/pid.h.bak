/**
 * @file pid.h
 * @brief Cascaded PID Control System
 */

#ifndef __PID_H
#define __PID_H

#include "main.h"

#define PID_DT            0.0025f  // 400Hz
#define PID_I_LIMIT       400.0f   // Anti-windup
#define MAX_TARGET_ANGLE  30.0f    // Max tilt in degrees
#define MAX_TARGET_YAW_RATE 150.0f // Max yaw speed in deg/s
uint16_t Compute_Descent_PWM(uint16_t vbat);
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float prev_measurement; // Used for Derivative on Measurement
} PID_Config;

void Compute_PID(EulerAngles* attitude, float gx, float gy, float gz, CommandStruct* target, PID_Output* correction);
void Reset_PID(void); // New function

#endif
