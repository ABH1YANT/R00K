/**
 * @file packet_handler.h
 * @brief GCS Communication Protocol Handler
 */

#ifndef PACKET_HANDLER_H
#define PACKET_HANDLER_H

#include <stdint.h>
#include "state.h"
#include "test_ahrs.h" // Required for AHRS_Diag_Data struct

/* Protocol Constants */
#define TLM_PKT_SIZE          7
#define CMD_PKT_SIZE          12
#define DIAG_PKT_SIZE         44  // Start(1) + Seq(1) + Data(41) + CRC(1)

/* Public API */
uint32_t Get_Last_Valid_Packet_Time(void);
uint8_t  CRC8(const uint8_t* data, uint16_t len);

void Build_Telemetry_Packet(uint8_t* tx_buf, uint8_t seq, uint8_t state, uint16_t vbat, uint8_t flags);
uint8_t Build_AHRS_Diagnostic_Packet(uint8_t* tx_buf, uint8_t seq, const AHRS_Diag_Data* diag);

uint8_t Parse_Command_Packet(const uint8_t* rx_buf, uint16_t len, CommandStruct* cmd);

#endif /* PACKET_HANDLER_H */