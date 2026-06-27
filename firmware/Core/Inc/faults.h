/**
 * @file faults.c/h
 * @brief System Health & Failsafe Monitoring
 * @details Responsible for:
 *          1. Battery Voltage Watchdog (Warning -> Descent -> Kill).
 *          2. Communication Link Watchdog (Triggers Descent if tether link is lost > 500ms).
 *          3. Kinematic Safety (Kill switch if drone tilts > 45 degrees).
 */

#ifndef __FAULTS_H
#define __FAULTS_H

#include "main.h"

// Thresholds from 03_firmware_architecture.txt
#define VBAT_WARNING  10800  // 10.8V
#define VBAT_DESCENT  10500  // 10.5V
#define VBAT_KILL     10200  // 10.2V

void Check_Battery_Faults(uint16_t vbat);
void Check_Link_Faults(uint32_t last_packet_time_ms);
void Check_Kinematic_Kill(float pitch, float roll);

#endif
