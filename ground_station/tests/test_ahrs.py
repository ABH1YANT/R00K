"""
File: tests/test_ahrs.py
Summary: Production-grade AHRS Diagnostic Utility. 
         Parses 44-byte binary packets from STM32 TEST_MODE.
"""

import serial
import struct
import time
import csv
import threading
import numpy as np
import matplotlib.pyplot as plt
from collections import deque
from datetime import datetime

# --- Configuration ---
SERIAL_PORT = 'COM3'  # Change to your RS-485 port
BAUD_RATE = 115200
START_BYTE = 0xAA
# Format: < (Little Endian), B (Start), B (Seq), 9f (Floats), 2H (U16), 2B (Flags, CRC)
# Total: 1+1 + 36 + 2+2 + 1+1 = 44 Bytes
PACKET_FORMAT = "<BBfffffffffHHBB"
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)

# Fault Bitmask (Matches test_ahrs.h)
FAULT_LABELS = {
    0x01: "MATH_ERR (NaN/Inf)",
    0x02: "ATTITUDE_JUMP",
    0x04: "GYRO_SPIKE",
    0x08: "IMU_HW_FAULT",
    0x10: "TIMING_VIOLATION",
    0x20: "QUAT_NORM_ERR"
}

class AHRSStats:
    """Computes rolling statistics for Euler angles."""
    def __init__(self, window_sec=30, hz=20):
        maxlen = window_sec * hz
        self.roll = deque(maxlen=maxlen)
        self.pitch = deque(maxlen=maxlen)
        self.yaw = deque(maxlen=maxlen)

    def update(self, r, p, y):
        self.roll.append(r)
        self.pitch.append(p)
        self.yaw.append(y)

    def get_stats(self, data_deque):
        if not data_deque: return [0]*5
        d = np.array(data_deque)
        return [np.mean(d), np.std(d), np.min(d), np.max(d), np.max(d)-np.min(d)]

class AHRSMonitor:
    def __init__(self):
        self.running = True
        self.ser = None
        self.stats = AHRSStats()
        
        # Telemetry Data
        self.data = {}
        self.fault_history = []
        self.total_rx = 0
        self.total_lost = 0
        self.last_seq = -1
        
        # Plotting Buffers
        self.plot_time = deque(maxlen=600)
        self.plot_r = deque(maxlen=600)
        self.plot_p = deque(maxlen=600)
        self.plot_y = deque(maxlen=600)

        # CSV Logging
        fname = datetime.now().strftime("ahrs_diag_%Y%m%d_%H%M%S.csv")
        self.csv_file = open(fname, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(["time", "seq", "roll", "pitch", "yaw", "a_mag", "g_mag", "freq", "ahrs_us", "flags"])

    def crc8(self, data):
        """Python implementation of the STM32 CRC8 (Poly 0x07)."""
        crc = 0
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ 0x07) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
        return crc

    def receiver(self):
        """Background thread for serial ingestion."""
        try:
            self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.5)
            self.ser.reset_input_buffer()
        except Exception as e:
            print(f"Serial Error: {e}")
            self.running = False
            return

        while self.running:
            if self.ser.in_waiting >= PACKET_SIZE:
                # Sync to Start Byte
                if self.ser.read(1)[0] != START_BYTE:
                    continue
                
                payload = bytes([START_BYTE]) + self.ser.read(PACKET_SIZE - 1)
                
                # Verify CRC
                if self.crc8(payload[:-1]) != payload[-1]:
                    continue

                # Unpack Binary Data
                try:
                    d = struct.unpack(PACKET_FORMAT, payload)
                    # Mapping: 0:Start, 1:Seq, 2:R, 3:P, 4:Y, 5:Amag, 6:Gmag, 7:Freq, 8:RmsR, 9:RmsP, 10:RmsY, 11:Ahrs, 12:Err, 13:Flags, 14:CRC
                    self.data = {
                        'seq': d[1], 'roll': d[2], 'pitch': d[3], 'yaw': d[4],
                        'a_mag': d[5], 'g_mag': d[6], 'freq': d[7],
                        'rms_r': d[8], 'rms_p': d[9], 'rms_y': d[10],
                        'ahrs_us': d[11], 'errors': d[12], 'flags': d[13]
                    }
                except Exception: continue

                # Sequence Tracking
                if self.last_seq != -1:
                    loss = (self.data['seq'] - self.last_seq - 1) & 0xFF
                    self.total_lost += loss
                self.last_seq = self.data['seq']
                self.total_rx += 1

                # Update Buffers
                self.stats.update(d[2], d[3], d[4])
                self.plot_time.append(time.perf_counter())
                self.plot_r.append(d[2]); self.plot_p.append(d[3]); self.plot_y.append(d[4])
                
                # Log to CSV
                self.csv_writer.writerow([time.time(), d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[11], hex(d[13])])

    def run(self):
        """Main thread for UI and Plotting."""
        threading.Thread(target=self.receiver, daemon=True).start()
        
        plt.ion()
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 8))
        plt.subplots_adjust(hspace=0.4)

        try:
            while self.running:
                if not self.data: 
                    time.sleep(0.1); continue

                # 1. Update Plots
                ax1.clear(); ax1.plot(list(self.plot_r), 'r'); ax1.set_ylabel("Roll (deg)")
                ax2.clear(); ax2.plot(list(self.plot_p), 'g'); ax2.set_ylabel("Pitch (deg)")
                ax3.clear(); ax3.plot(list(self.plot_y), 'b'); ax3.set_ylabel("Yaw (deg)")
                plt.pause(0.01)

                # 2. Console UI
                print("\033c", end="") # Clear screen
                print(f"=== AHRS DIAGNOSTIC MODE (20Hz) ===")
                print(f"ATTITUDE: R:{self.data['roll']:7.2f} P:{self.data['pitch']:7.2f} Y:{self.data['yaw']:7.2f}")
                print(f"RMS NOISE:R:{self.data['rms_r']:7.4f} P:{self.data['rms_p']:7.4f} Y:{self.data['rms_y']:7.4f}")
                print(f"SENSORS:  Acc:{self.data['a_mag']:5.3f}g  Gyro:{self.data['g_mag']:5.3f}r/s")
                print(f"TIMING:   Loop:{self.data['freq']:5.1f}Hz  AHRS:{self.data['ahrs_us']:4d}us")
                print(f"LINK:     RX:{self.total_rx:<6} Lost:{self.total_lost:<4} Errors:{self.data['errors']}")
                
                # Decode Flags
                active_faults = [label for mask, label in FAULT_LABELS.items() if self.data['flags'] & mask]
                flag_str = "|".join(active_faults) if active_faults else "HEALTHY"
                print(f"FLAGS:    [{flag_str}]")
                
                # Stats Summary
                r_stats = self.stats.get_stats(self.stats.roll)
                print(f"\n30s DRIFT: R:{r_stats[4]:.2f} P:{self.stats.get_stats(self.stats.pitch)[4]:.2f}")
                
                time.sleep(0.05)
        except KeyboardInterrupt:
            self.running = False
        finally:
            self.cleanup()

    def cleanup(self):
        print("\nClosing Log and Serial...")
        self.csv_file.close()
        if self.ser: self.ser.close()
        plt.close('all')

if __name__ == "__main__":
    AHRSMonitor().run()