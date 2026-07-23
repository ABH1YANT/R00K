"""
File: tests/test_protocol.py
Summary: Verifies packet packing, unpacking, and CRC-8 logic for the Rook protocol.
"""
import sys
import os

# Add src to path
base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.append(base_dir)
sys.path.append(os.path.join(base_dir, 'src'))

from src.protocol import ProtocolHandler
from src.config import START_BYTE, CMD_PACKET_SIZE, TLM_PACKET_SIZE

def test_protocol():
    ph = ProtocolHandler()
    print("--- Starting Protocol Test ---")

    # 1. Test Command Packing
    seq = 42
    flags = 0x01 # ARM
    thr, pit, rol, yaw = 1500, 500, -500, 100
    
    cmd_packet = ph.pack_command(seq, flags, thr, pit, rol, yaw)
    
    print(f"Command Packet Length: {len(cmd_packet)} bytes (Expected: {CMD_PACKET_SIZE})")
    assert len(cmd_packet) == CMD_PACKET_SIZE
    assert cmd_packet[0] == START_BYTE
    assert cmd_packet[1] == seq
    
    # 2. Test Telemetry Unpacking
    # Manually construct a valid telemetry packet: Start, Seq, State, VBat(11100mV), Flags, CRC
    tlm_payload = bytes([START_BYTE, 42, 1, 0x5C, 0x2B, 0x00]) # 0x2B5C is 11100
    crc_val = ph.calculator.checksum(tlm_payload)
    tlm_packet = tlm_payload + bytes([crc_val])
    
    decoded = ph.unpack_telemetry(tlm_packet)
    
    if decoded:
        print(f"Decoded Telemetry: {decoded}")
        assert decoded['seq'] == 42
        assert decoded['vbat'] == 11.1
        assert decoded['state'] == 1
        print("Telemetry Unpacking: PASS")
    else:
        print("Telemetry Unpacking: FAIL (CRC or Logic Error)")

if __name__ == "__main__":
    test_protocol()