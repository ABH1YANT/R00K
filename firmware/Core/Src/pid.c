/**
 * @file pid.h
 * @brief Cascaded PID Control System
 */

#include "pid.h"

// Initial Tuning Constants (These will need adjustment during flight tests)
PID_Config roll_angle_pid  = {2.0f, 0.0f, 0.0f, 0.0f, 0.0f};
PID_Config roll_rate_pid   = {1.5f, 0.05f, 0.02f, 0.0f, 0.0f};

PID_Config pitch_angle_pid = {2.0f, 0.0f, 0.0f, 0.0f, 0.0f};
PID_Config pitch_rate_pid  = {1.5f, 0.05f, 0.02f, 0.0f, 0.0f};

PID_Config yaw_rate_pid    = {2.5f, 0.1f, 0.0f, 0.0f, 0.0f};

float dt = 0.0025f; // 400Hz = 2.5ms

float run_pid_axis(float target, float actual, PID_Config* config) {
    float error = target - actual;

    // Proportional
    float P = config->Kp * error;

    // Integral (with Anti-Windup)
    config->integral += error * dt;
    if (config->integral > 400) config->integral = 400;   // Clamp
    if (config->integral < -400) config->integral = -400;
    float I = config->Ki * config->integral;

    // Derivative
    float D = config->Kd * (error - config->prev_error) / dt;
    config->prev_error = error;

    return P + I + D;
}

void Compute_PID(EulerAngles* attitude, CommandStruct* target, PID_Output* correction) {

    // --- ROLL AXIS ---
    // Outer Loop: Angle -> Target Rate
    float target_roll_rate = run_pid_axis((float)target->roll, attitude->roll, &roll_angle_pid);
    // Inner Loop: Rate -> Motor Adjustment
    // (Note: In a real MPU6050 setup, you'd use raw Gyro data for 'actual' rate)
    correction->m1 = run_pid_axis(target_roll_rate, 0, &roll_rate_pid); // m1 used as Roll output

    // --- PITCH AXIS ---
    float target_pitch_rate = run_pid_axis((float)target->pitch, attitude->pitch, &pitch_angle_pid);
    correction->m2 = run_pid_axis(target_pitch_rate, 0, &pitch_rate_pid); // m2 used as Pitch output

    // --- YAW AXIS ---
    // Yaw usually only has a Rate loop for stability
    correction->m3 = run_pid_axis((float)target->yaw, 0, &yaw_rate_pid); // m3 used as Yaw output
}
