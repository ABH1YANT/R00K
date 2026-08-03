import serial
import struct
import time
import csv
import threading
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
from datetime import datetime

# --- Configuration ---
SERIAL_PORT = 'COM4' 
BAUD_RATE = 115200
START_BYTE = 0xAA
# Format: < (Little Endian)
# B (Start), B (Seq), 9f (Floats), 2H (U16), 2B (Flags, CRC)
# Total: 1 + 1 + (9*4) + 2 + 2 + 1 + 1 = 44 Bytes
PACKET_FORMAT = "<BBfffffffffHHBB"
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)

# Fault Bitmask (Matches test_ahrs.h)
FAULT_LABELS = {
    0x01: "MATH_ERR",
    0x02: "ATT_JUMP",
    0x04: "GYRO_SPIKE",
    0x08: "IMU_FAULT",
    0x10: "TIMING_ERR",
    0x20: "QUAT_ERR"
}

class AHRSMonitor:
    def __init__(self):
        self.running = True
        self.data = None
        
        # Statistics
        self.total_rx = 0
        self.total_lost = 0
        self.last_seq = -1
        self.start_time = time.time()
        
        # Plotting Buffers (600 points = 30 seconds at 20Hz)
        self.plot_r = deque([0.0]*600, maxlen=600)
        self.plot_p = deque([0.0]*600, maxlen=600)
        self.plot_y = deque([0.0]*600, maxlen=600)

        # CSV Logging Setup
        timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_filename = f"ahrs_diag_{timestamp_str}.csv"
        self.csv_file = open(self.csv_filename, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "Time_ms", "Seq", "Roll", "Pitch", "Yaw", 
            "AccMag", "GyroMag", "LoopHz", "RmsR", "RmsP", "RmsY", 
            "Ahrs_us", "ErrCount", "Flags"
        ])

        # Serial Initialization
        try:
            self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
            self.ser.reset_input_buffer()
            print(f"Connected to {SERIAL_PORT}. Logging to {self.csv_filename}")
        except Exception as e:
            print(f"Serial Error: {e}")
            exit(1)

        # UI Setup
        self.fig, (self.ax1, self.ax2, self.ax3) = plt.subplots(3, 1, figsize=(10, 8))
        self.fig.canvas.manager.set_window_title('Rook AHRS Diagnostic Utility')
        
        self.line_r, = self.ax1.plot(range(600), [0]*600, 'r-', label="Roll")
        self.line_p, = self.ax2.plot(range(600), [0]*600, 'g-', label="Pitch")
        self.line_y, = self.ax3.plot(range(600), [0]*600, 'b-', label="Yaw")

        for ax, lbl in zip([self.ax1, self.ax2, self.ax3], ["Roll", "Pitch", "Yaw"]):
            ax.set_ylim(-180, 180)
            ax.set_ylabel(f"{lbl} (deg)")
            ax.grid(True, alpha=0.2)
            ax.legend(loc='upper right')

        plt.subplots_adjust(hspace=0.35, left=0.1, right=0.95, top=0.95, bottom=0.05)

    def crc8(self, data):
        """STM32-Compatible CRC8 (Poly 0x07)"""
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
        """Background thread: Handles byte-level synchronization and parsing."""
        while self.running:
            if self.ser.in_waiting >= PACKET_SIZE:
                # 1. Look for Start Byte
                byte = self.ser.read(1)
                if byte[0] != START_BYTE:
                    continue
                
                # 2. Peek at the rest of the potential packet
                payload_rest = self.ser.read(PACKET_SIZE - 1)
                if len(payload_rest) < PACKET_SIZE - 1:
                    continue
                
                full_packet = byte + payload_rest
                
                # 3. Verify Integrity
                if self.crc8(full_packet[:-1]) == full_packet[-1]:
                    self.parse_packet(full_packet)
                else:
                    # CRC Failed: We might be misaligned. 
                    # The next loop will find the next 0xAA.
                    pass

    def parse_packet(self, packet):
        try:
            d = struct.unpack(PACKET_FORMAT, packet)
            
            # Map unpacked tuple to readable dictionary
            # 0:Start, 1:Seq, 2:Roll, 3:Pitch, 4:Yaw, 5:AccMag, 6:GyroMag, 
            # 7:LoopHz, 8:RmsR, 9:RmsP, 10:RmsY, 11:Ahrs_us, 12:ErrCount, 13:Flags
            self.data = {
                'seq': d[1], 'roll': d[2], 'pitch': d[3], 'yaw': d[4],
                'a_mag': d[5], 'g_mag': d[6], 'freq': d[7],
                'rms_r': d[8], 'rms_p': d[9], 'rms_y': d[10],
                'ahrs_us': d[11], 'errors': d[12], 'flags': d[13]
            }

            # Track Packet Loss
            if self.last_seq != -1:
                # Handle 8-bit rollover (255 -> 0)
                diff = (self.data['seq'] - self.last_seq - 1) & 0xFF
                self.total_lost += diff
            
            self.last_seq = self.data['seq']
            self.total_rx += 1

            # Update Plotting Buffers
            self.plot_r.append(d[2])
            self.plot_p.append(d[3])
            self.plot_y.append(d[4])

            # Log to CSV
            elapsed_ms = int((time.time() - self.start_time) * 1000)
            self.csv_writer.writerow([elapsed_ms] + list(d[1:-1]) + [hex(d[13])])

        except Exception as e:
            print(f"Parse Error: {e}")

    def update_plot(self, frame):
        if not self.data:
            return self.line_r, self.line_p, self.line_y

        # Update Graph Lines
        self.line_r.set_ydata(list(self.plot_r))
        self.line_p.set_ydata(list(self.plot_p))
        self.line_y.set_ydata(list(self.plot_y))

        # Update Console Status
        quality = (self.total_rx / (self.total_rx + self.total_lost)) * 100 if (self.total_rx + self.total_lost) > 0 else 0
        
        # Decode Fault Flags
        active_faults = [label for mask, label in FAULT_LABELS.items() if self.data['flags'] & mask]
        fault_str = "|".join(active_faults) if active_faults else "HEALTHY"

        print(f"\033[H\033[J", end="") # Clear Screen
        print(f"=== ROOK AHRS DIAGNOSTIC MONITOR ===")
        print(f"Link:    RX: {self.total_rx:<6} Lost: {self.total_lost:<4} Quality: {quality:5.1f}%")
        print(f"Timing:  Loop: {self.data['freq']:5.1f} Hz  AHRS: {self.data['ahrs_us']:3} us")
        print(f"Sensors: Acc: {self.data['a_mag']:5.3f} g   Gyro: {self.data['g_mag']:5.3f} r/s")
        print(f"------------------------------------")
        print(f"Roll:    {self.data['roll']:7.2f}°  (RMS Noise: {self.data['rms_r']:.4f})")
        print(f"Pitch:   {self.data['pitch']:7.2f}°  (RMS Noise: {self.data['rms_p']:.4f})")
        print(f"Yaw:     {self.data['yaw']:7.2f}°  (RMS Noise: {self.data['rms_y']:.4f})")
        print(f"------------------------------------")
        print(f"Status:  [{fault_str}]  McuErrors: {self.data['errors']}")
        
        return self.line_r, self.line_p, self.line_y

    def start(self):
        # Start background receiver
        t = threading.Thread(target=self.receiver, daemon=True)
        t.start()

        # Start Animation
        self.ani = FuncAnimation(self.fig, self.update_plot, interval=50, blit=False, cache_frame_data=False)
        
        try:
            plt.show()
        except KeyboardInterrupt:
            pass
        finally:
            self.running = False
            self.csv_file.close()
            self.ser.close()
            print(f"\nSession saved to {self.csv_filename}")

if __name__ == "__main__":
    AHRSMonitor().start()