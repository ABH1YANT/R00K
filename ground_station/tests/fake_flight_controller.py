"""
File: tests/fake_flight_controller.py
Summary: Simulates STM32 RS-485 behavior. Listens for commands and echoes telemetry.
"""
import sys
import os
import serial
import time
import struct

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.append(base_dir)
sys.path.append(os.path.join(base_dir, 'src'))

from src.protocol import ProtocolHandler
from src.config import START_BYTE, CMD_PACKET_SIZE

# CONFIG: Use the "other end" of your virtual serial pair
FAKE_MCU_PORT = 'COM4' 

def run_fake_mcu():
    ph = ProtocolHandler()
    try:
        ser = serial.Serial(FAKE_MCU_PORT, 115200, timeout=0.1)
        print(f"Fake MCU active on {FAKE_MCU_PORT}...")
    except Exception as e:
        print(f"Error: {e}")
        return

    state = 0 # IDLE
    vbat = 11500 # 11.5V

    while True:
        # 1. Look for Command
        data = ser.read(CMD_PACKET_SIZE)
        if len(data) == CMD_PACKET_SIZE and data[0] == START_BYTE:
            # Validate CRC
            payload = data[:11]
            received_crc = data[11]
            
            if ph.calculator.verify(payload, received_crc):
                _, seq, flags, thr, pit, rol, yaw = struct.unpack("<BBBHhhh", payload)
                
                # Logic simulation
                if flags & 0x02: state = 3 # KILL
                elif flags & 0x01: state = 1 # ARMED
                
                print(f"RX CMD: Seq={seq} Thr={thr} State={state}")

                # 2. Send Telemetry Response
                # Start(1), Seq(1), State(1), VBat(2), Flags(1), CRC(1)
                tlm_payload = struct.pack("<BBBHB", START_BYTE, seq, state, vbat, 0)
                crc_val = ph.calculator.checksum(tlm_payload)
                ser.write(tlm_payload + struct.pack("B", crc_val))
                
                # Simulate slight battery drain
                vbat = max(9000, vbat - 1)
            else:
                print("RX CMD: CRC Error")

if __name__ == "__main__":
    run_fake_mcu()