#include "packet_handler.h" // (Change to "gcs_link.h" if you renamed it!)

// ==========================================
// Subtask 2.1: Real CRC-8 Calculation
// ==========================================

extern uint32_t last_valid_packet_time;

uint32_t Get_Last_Valid_Packet_Time(void)
{
    return last_valid_packet_time;
}
uint8_t CRC8(uint8_t* data, uint16_t len) {
    uint8_t crc = 0x00; // Starting value

    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i]; // XOR the current byte into the CRC

        // Process all 8 bits of the current byte
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) { // If the highest bit is 1
                crc = (crc << 1) ^ 0x07; // Shift left and XOR with polynomial 0x07
            } else {
                crc <<= 1; // Just shift left
            }
        }
    }
    return crc;
}

// ==========================================
// Subtask 1.4: Build Telemetry Packet
// ==========================================
void Build_Telemetry_Packet(uint8_t* tx_buf, uint8_t seq, uint8_t state, uint16_t vbat, uint8_t flags) {

    tx_buf[0] = 0xAA;                   // START_BYTE
    tx_buf[1] = seq;                    // Echoed Sequence Number
    tx_buf[2] = state;                  // Drone State

    tx_buf[3] = (uint8_t)(vbat >> 8);   // VBAT High Byte
    tx_buf[4] = (uint8_t)(vbat & 0xFF); // VBAT Low Byte

    tx_buf[5] = flags;                  // Telemetry Flags

    // <-- UPDATED: Now we use the REAL CRC8 function!
    // We calculate the CRC over the first 6 bytes (indexes 0 through 5)
    tx_buf[6] = CRC8(tx_buf, 6);
}

// ==========================================
// Subtask 2.2: Parse Command Packet
// ==========================================
uint8_t Parse_Command_Packet(uint8_t* rx_buf, CommandStruct* cmd) {

    // 1. Check if the packet starts with our expected START_BYTE (0x55)
    if (rx_buf[0] != 0x55) {
        return 0; // Invalid packet, throw it away!
    }

    // 2. The Security Guard: Check the CRC!
    // The packet is 12 bytes total. The first 11 bytes are data, the 12th byte (index 11) is the CRC.
    uint8_t calculated_crc = CRC8(rx_buf, 11);

    if (calculated_crc != rx_buf[11]) {
        return 0; // CRC failed! The tether corrupted the data. Throw it away!
    }

    cmd->sequence_number = rx_buf[1];

    // Decode the flags byte
    cmd->arm_flag  = (rx_buf[2] & 0x01) ? 1 : 0;
    cmd->kill_flag = (rx_buf[2] & 0x02) ? 1 : 0;

    // Glue 16-bit integers back together: (HighByte << 8) | LowByte
    cmd->throttle = (uint16_t)((rx_buf[3] << 8) | rx_buf[4]);
    cmd->pitch    = (int16_t) ((rx_buf[5] << 8) | rx_buf[6]);
    cmd->roll     = (int16_t) ((rx_buf[7] << 8) | rx_buf[8]);
    cmd->yaw      = (int16_t) ((rx_buf[9] << 8) | rx_buf[10]);

    return 1; // Success! We parsed a valid command.
}
