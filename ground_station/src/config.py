"""
File: config.py
Summary: Configuration constants and bitmask definitions.
"""

# Serial Settings
SERIAL_PORT = 'COM3'
BAUD_RATE = 115200
COMMS_RATE_HZ = 20
COMMS_PERIOD = 1.0 / COMMS_RATE_HZ
RECEIVE_TIMEOUT = 0.020

# Protocol Constants
START_BYTE = 0xAA
CMD_PACKET_SIZE = 12 
TLM_PACKET_SIZE = 7

# Keyboard Control Settings
# At 60 FPS, a step of 5 means 300 units/sec. 
# 1000 to 2000 takes ~3.33 seconds.
THROTTLE_STEP = 5     
ARM_HOLD_TIME = 2.0   

# Ground Station States (Internal)
GS_UNARMED = 0
GS_ARMED = 1
GS_ESTOP = 2

# Flight States (from Telemetry)
STATE_IDLE = 0
STATE_ARMED = 1
STATE_DESCENT = 2
STATE_KILL = 3

# Command Flags (Outbound)
FLAG_ARM = (1 << 0)
FLAG_KILL = (1 << 1)

# Telemetry Flags (Inbound)
FLAG_LOW_BATTERY = (1 << 0)
FLAG_IMU_FAULT   = (1 << 1)
FLAG_COMM_WARN   = (1 << 2)