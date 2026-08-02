/**
 * @file packet_handler.c
 * @brief GCS Communication Protocol Handler
 */

#include "packet_handler.h"
#include "state.h"

// External variable updated in usart.c upon successful packet reception
extern uint32_t last_valid_packet_time;

/**
 * @brief Returns the timestamp of the last valid command received.
 */
uint32_t Get_Last_Valid_Packet_Time(void) {
    return last_valid_packet_time;
}

/**
 * @brief Calculates a CRC-8 checksum using polynomial 0x07.
 * @param data Pointer to the data buffer (const protected).
 * @param len Number of bytes to process.
 * @return Calculated 8-bit CRC.
 */
uint8_t CRC8(const uint8_t* data, uint16_t len) {
    uint8_t crc = 0x00;

    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];

        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief Builds a 7-byte telemetry packet for transmission to GCS.
 * @param tx_buf Destination buffer (minimum 7 bytes).
 * @param seq Sequence number to echo.
 * @param state Current flight state.
 * @param vbat Battery voltage in mV.
 * @param flags System status flags.
 */
void Build_Telemetry_Packet(uint8_t* tx_buf, uint8_t seq, uint8_t state, uint16_t vbat, uint8_t flags) {
    tx_buf[0] = 0xAA;                   // START_BYTE
    tx_buf[1] = seq;                    // Echoed Sequence Number
    tx_buf[2] = state;                  // Drone State
    tx_buf[3] = (uint8_t)(vbat >> 8);   // VBAT High Byte
    tx_buf[4] = (uint8_t)(vbat & 0xFF); // VBAT Low Byte
    tx_buf[5] = flags;                  // Telemetry Flags

    // Calculate CRC over the first 6 bytes
    tx_buf[6] = CRC8(tx_buf, 6);
}

/**
 * @brief Parses a raw command packet from the GCS.
 * @param rx_buf Pointer to the raw received data (const protected).
 * @param len Number of bytes actually received by the UART DMA.
 * @param cmd Pointer to the destination CommandStruct.
 * @return 1 if packet is valid and parsed, 0 if invalid (length, header, or CRC failure).
 */
uint8_t Parse_Command_Packet(const uint8_t* rx_buf, uint16_t len, CommandStruct* cmd) {
    // 1. Strict Length Validation
    // Prevents parsing noise or truncated packets
    if (len != 12) {
        return 0;
    }

    // 2. Header Validation
    if (rx_buf[0] != 0x55) {
        return 0;
    }

    // 3. CRC Verification
    // Calculate CRC over the first 11 bytes and compare with the 12th byte
    uint8_t calculated_crc = CRC8(rx_buf, 11);
    if (calculated_crc != rx_buf[11]) {
        return 0;
    }

    // 4. Data Decoding
    // If we reached here, the packet is guaranteed valid.
    cmd->sequence_number = rx_buf[1];

    // Decode flags (Bit 0: Arm, Bit 1: Kill)
    cmd->arm_flag  = (rx_buf[2] & 0x01) ? 1 : 0;
    cmd->kill_flag = (rx_buf[2] & 0x02) ? 1 : 0;

    // Reconstruct 16-bit integers (Big Endian)
    cmd->throttle = (uint16_t)((rx_buf[3] << 8) | rx_buf[4]);
    cmd->pitch    = (int16_t) ((rx_buf[5] << 8) | rx_buf[6]);
    cmd->roll     = (int16_t) ((rx_buf[7] << 8) | rx_buf[8]);
    cmd->yaw      = (int16_t) ((rx_buf[9] << 8) | rx_buf[10]);

    return 1; // Success
}