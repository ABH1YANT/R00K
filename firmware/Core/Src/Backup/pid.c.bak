/**
 * @file pid.h/c
 * @brief Cascaded PID Control System
 */

#include "pid.h"
#include "faults.h"
// Tuning Parameters
PID_Config roll_angle_pid  = {2.5f, 0.0f, 0.0f, 0.0f, 0.0f};
PID_Config roll_rate_pid   = {1.2f, 0.05f, 0.015f, 0.0f, 0.0f};

PID_Config pitch_angle_pid = {2.5f, 0.0f, 0.0f, 0.0f, 0.0f};
PID_Config pitch_rate_pid  = {1.2f, 0.05f, 0.015f, 0.0f, 0.0f};

PID_Config yaw_rate_pid    = {2.8f, 0.12f, 0.0f, 0.0f, 0.0f};

static int16_t clamp_i16(int16_t v, int16_t min, int16_t max) {
    if (v < min) return min;
    if (v > max) return max;
    return v;
}

void Reset_PID(void) {
    PID_Config* configs[] = {&roll_angle_pid, &roll_rate_pid, &pitch_angle_pid, &pitch_rate_pid, &yaw_rate_pid};
    for(int i=0; i<5; i++) {
        configs[i]->integral = 0.0f;
        configs[i]->prev_measurement = 0.0f;
    }
}

float run_pid(float target, float actual, PID_Config* config) {
    float error = target - actual;

    // P-Term
    float P = config->Kp * error;

    // I-Term
    config->integral += error * PID_DT;
    if (config->integral > PID_I_LIMIT) config->integral = PID_I_LIMIT;
    if (config->integral < -PID_I_LIMIT) config->integral = -PID_I_LIMIT;
    float I = config->Ki * config->integral;

    // D-Term (Derivative on Measurement)
    float D = -config->Kd * (actual - config->prev_measurement) / PID_DT;
    config->prev_measurement = actual;

    return P + I + D;
}

void Compute_PID(EulerAngles* attitude, float gx, float gy, float gz, CommandStruct* target, PID_Output* correction) {

    // 1. Clamp and Normalize Joystick Inputs
    int16_t p_in = clamp_i16(target->pitch, -32767, 32767);
    int16_t r_in = clamp_i16(target->roll,  -32767, 32767);
    int16_t y_in = clamp_i16(target->yaw,   -32767, 32767);

    float desired_pitch = (p_in / 32767.0f) * MAX_TARGET_ANGLE;
    float desired_roll  = (r_in / 32767.0f) * MAX_TARGET_ANGLE;
    float desired_yaw_rate = (y_in / 32767.0f) * MAX_TARGET_YAW_RATE;

    // 2. Cascaded Loops (Roll)
    float target_roll_rate = run_pid(desired_roll, attitude->roll, &roll_angle_pid);
    correction->roll = run_pid(target_roll_rate, gx, &roll_rate_pid);

    // 3. Cascaded Loops (Pitch)
    float target_pitch_rate = run_pid(desired_pitch, attitude->pitch, &pitch_angle_pid);
    correction->pitch = run_pid(target_pitch_rate, gy, &pitch_rate_pid);

    // 4. Yaw Rate Loop
    correction->yaw = run_pid(desired_yaw_rate, gz, &yaw_rate_pid);
}
uint16_t Compute_Descent_PWM(uint16_t vbat)
{
    /* Emergency kill */
    if (vbat <= VBAT_KILL)
        return 1000;

    /* Gentle descent */
    if (vbat <= VBAT_DESCENT)
        return 1350;

    /* Normal hold */
    return 1500;
}