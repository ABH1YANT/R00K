/**
 * @file packet_handler.c
 * @brief GCS Communication Protocol Handler
 */

#include "packet_handler.h"
#include <string.h> // For memcpy

extern uint32_t last_valid_packet_time;

uint32_t Get_Last_Valid_Packet_Time(void) {
    return last_valid_packet_time;
}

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
 * @brief Builds a 44-byte diagnostic packet for TEST_MODE.
 * @param tx_buf Destination buffer (minimum 44 bytes).
 * @param seq Sequence number to echo.
 * @param diag Pointer to the diagnostic data structure.
 * @return Length of the generated packet (44).
 */
uint8_t Build_AHRS_Diagnostic_Packet(uint8_t* tx_buf, uint8_t seq, const AHRS_Diag_Data* diag) {
    uint8_t idx = 0;

    // 1. Header & Sequence
    tx_buf[idx++] = 0xAA; 
    tx_buf[idx++] = seq;

    // 2. Serialize Floats (4 bytes each, Little Endian)
    // We use memcpy to avoid alignment issues on the buffer pointer
    memcpy(&tx_buf[idx], &diag->roll, 4);      idx += 4;
    memcpy(&tx_buf[idx], &diag->pitch, 4);     idx += 4;
    memcpy(&tx_buf[idx], &diag->yaw, 4);       idx += 4;
    memcpy(&tx_buf[idx], &diag->accel_mag, 4); idx += 4;
    memcpy(&tx_buf[idx], &diag->gyro_mag, 4);  idx += 4;
    memcpy(&tx_buf[idx], &diag->loop_freq, 4); idx += 4;
    memcpy(&tx_buf[idx], &diag->rms_roll, 4);  idx += 4;
    memcpy(&tx_buf[idx], &diag->rms_pitch, 4); idx += 4;
    memcpy(&tx_buf[idx], &diag->rms_yaw, 4);   idx += 4;

    // 3. Serialize U16s (2 bytes each, Little Endian)
    memcpy(&tx_buf[idx], &diag->ahrs_us, 2);     idx += 2;
    memcpy(&tx_buf[idx], &diag->error_count, 2); idx += 2;

    // 4. Serialize U8s (1 byte)
    tx_buf[idx++] = diag->fault_flags;

    // 5. CRC8 (Calculated over bytes 0 to 42)
    tx_buf[idx] = CRC8(tx_buf, idx);
    idx++;

    return idx; // Returns 44
}

void Build_Telemetry_Packet(uint8_t* tx_buf, uint8_t seq, uint8_t state, uint16_t vbat, uint8_t flags) {
    tx_buf[0] = 0xAA;
    tx_buf[1] = seq;
    tx_buf[2] = state;
    tx_buf[3] = (uint8_t)(vbat >> 8);
    tx_buf[4] = (uint8_t)(vbat & 0xFF);
    tx_buf[5] = flags;
    tx_buf[6] = CRC8(tx_buf, 6);
}

uint8_t Parse_Command_Packet(const uint8_t* rx_buf, uint16_t len, CommandStruct* cmd) {
    if (len != CMD_PKT_SIZE) return 0;
    if (rx_buf[0] != 0x55) return 0;
    if (CRC8(rx_buf, 11) != rx_buf[11]) return 0;

    cmd->sequence_number = rx_buf[1];
    cmd->arm_flag  = (rx_buf[2] & 0x01) ? 1 : 0;
    cmd->kill_flag = (rx_buf[2] & 0x02) ? 1 : 0;
    cmd->throttle = (uint16_t)((rx_buf[3] << 8) | rx_buf[4]);
    cmd->pitch    = (int16_t) ((rx_buf[5] << 8) | rx_buf[6]);
    cmd->roll     = (int16_t) ((rx_buf[7] << 8) | rx_buf[8]);
    cmd->yaw      = (int16_t) ((rx_buf[9] << 8) | rx_buf[10]);

    return 1;
}