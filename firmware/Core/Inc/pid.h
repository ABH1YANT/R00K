/**
 * @file pid.h
 * @brief Cascaded PID Control System
 */

#ifndef __PID_H
#define __PID_H

#include "main.h"

// PID Gain Structure
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float prev_error;
} PID_Config;

// Function to compute PID corrections
void Compute_PID(EulerAngles* attitude, CommandStruct* target, PID_Output* correction);

#endif
