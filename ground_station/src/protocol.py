"""
File: protocol.py
Summary: Binary packet packing/unpacking with CRC-8 validation.
"""
import struct
from crc import Calculator, Crc8
from config import START_BYTE

class ProtocolHandler:
    def __init__(self):
        self.calculator = Calculator(Crc8.CCITT)

    def pack_command(self, seq, flags, throttle, pitch, roll, yaw) -> bytes:
        # Layout: Start(1), Seq(1), Flags(1), Thr(H:2), Pit(h:2), Rol(h:2), Yaw(h:2), CRC(1)
        packet_format = "<BBBHhhh" 
        payload = struct.pack(packet_format, START_BYTE, seq, flags, throttle, pitch, roll, yaw)
        crc_val = self.calculator.checksum(payload)
        return payload + struct.pack("<B", crc_val)

    def unpack_telemetry(self, data: bytes):
        if len(data) != 7 or data[0] != START_BYTE:
            return None
        payload = data[:6]
        if not self.calculator.verify(payload, data[6]):
            return None
        _, seq, state, vbat_raw, flags = struct.unpack("<BBBHB", payload)
        return {"seq": seq, "state": state, "vbat": vbat_raw / 1000.0, "flags": flags}