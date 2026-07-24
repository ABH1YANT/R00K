#ifndef PACKET_HANDLER_H
#define PACKET_HANDLER_H

#include <stdint.h>

// Command Structure used by the control loop
#include "main.h"
uint32_t Get_Last_Valid_Packet_Time(void);
// --- Task 1 & 2 Prototypes ---
void Build_Telemetry_Packet(uint8_t* tx_buf, uint8_t seq, uint8_t state, uint16_t vbat, uint8_t flags);
uint8_t CRC8(uint8_t* data, uint16_t len);

// <-- NEW: Subtask 2.2 Prototype
uint8_t Parse_Command_Packet(uint8_t* rx_buf, CommandStruct* cmd);

#endif
