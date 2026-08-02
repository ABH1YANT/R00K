#include "state.h"
#include "faults.h"
#include "pid.h"
#include "mpu6050.h"
#include "packet_handler.h"

// Filter coefficients for autonomous descent
// These values prevent abrupt throttle changes when the system takes over control
#define DESCENT_PWM_FILTER_ALPHA 0.98f
#define DESCENT_PWM_FILTER_BETA  0.02f

static FlightState_t last_state = STATE_IDLE;
static uint32_t recovery_timer = 0;
static float smoothed_descent_pwm = 1500.0f;

void Update_State_Machine(CommandStruct* cmd, uint16_t vbat, uint32_t current_time_ms) {
    uint8_t link_ok = (current_time_ms - Get_Last_Valid_Packet_Time() < 200);
    uint8_t healthy = !Has_Active_Faults();

    // Detect entry into DESCENT to initialize the smoothing filter
    if (CurrentState == STATE_DESCENT && last_state != STATE_DESCENT) {
        smoothed_descent_pwm = (float)cmd->throttle;
    }

    switch (CurrentState) {
        case STATE_IDLE:
            if (cmd->arm_flag && cmd->throttle <= 1050 && !cmd->kill_flag &&
                Is_IMU_Ready() && link_ok && healthy) {

                Reset_PID(); // Immediate Reset
                CurrentState = STATE_ARMED;
            }
            break;

        case STATE_ARMED:
            if (cmd->kill_flag) CurrentState = STATE_KILL;
            break;

        case STATE_DESCENT:
        {
            // Braces added to create a new scope for variable declarations
            float target_pwm = (float)Compute_Descent_PWM(vbat);
            
            // Apply exponential smoothing to prevent abrupt throttle jumps 
            // when transitioning from manual to autonomous control.
            smoothed_descent_pwm = (DESCENT_PWM_FILTER_ALPHA * smoothed_descent_pwm) + 
                                   (DESCENT_PWM_FILTER_BETA * target_pwm);
            
            cmd->throttle = (uint16_t)smoothed_descent_pwm;

            // Recovery with Hysteresis (10.8V) and 200ms persistence
            if (vbat > 10800 && link_ok && healthy) {
                if (recovery_timer == 0) recovery_timer = current_time_ms;
                else if (current_time_ms - recovery_timer >= 200) {

                    Reset_PID(); // Immediate Reset on Recovery
                    CurrentState = STATE_ARMED;
                    recovery_timer = 0;
                }
            } else {
                recovery_timer = 0;
            }

            if (cmd->kill_flag) CurrentState = STATE_KILL;
            break;
        }

        case STATE_KILL:
            cmd->throttle = 1000;
            cmd->arm_flag = 0;
            cmd->kill_flag = 1;
            break;
    }

    last_state = CurrentState;
}