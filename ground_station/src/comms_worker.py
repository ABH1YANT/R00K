"""
File: comms_worker.py
Summary: Robust RS-485 communication thread with diagnostic tracking, 
         stale telemetry management, and precise timing.
"""
import time
import serial
import threading
import queue
from protocol import ProtocolHandler
from config import *

class CommsThread(threading.Thread):
    def __init__(self, cmd_queue, tlm_queue):
        super().__init__(daemon=True)
        self.cmd_queue = cmd_queue
        self.tlm_queue = tlm_queue
        self.protocol = ProtocolHandler()
        self.ser = None
        self.running = True
        
        # Stats and Health
        self.sequence_number = 0
        self.consecutive_drops = 0
        self.total_sent = 0
        self.total_received = 0
        self.total_drops = 0

        # Persistent Command (Heartbeat)
        self.last_command = {
            "flags": 0,
            "throttle": 1000,
            "pitch": 0,
            "roll": 0,
            "yaw": 0
        }

    @property
    def link_ok(self):
        """Returns True if the link has not timed out (1 second threshold)."""
        return self.consecutive_drops < 20

    @property
    def success_rate(self):
        """Returns the percentage of successful round-trips."""
        if self.total_sent == 0:
            return 0.0
        return (self.total_received / self.total_sent) * 100

    def register_drop(self, reason="Timeout/Error"):
        """Consistently update drop statistics."""
        self.consecutive_drops += 1
        self.total_drops += 1
        # Optional: log the reason for debugging
        # print(f"Drop: {reason}")

    def run(self):
        try:
            self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=RECEIVE_TIMEOUT)
            # Reset buffers ONLY ONCE at startup to clear noise from port initialization
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
        except Exception as e:
            print(f"Serial Connection Failed: {e}")
            self.running = False
            return

        next_call = time.perf_counter()

        while self.running:
            # 1. Get the absolute latest command from the GUI
            while True:
                try:
                    self.last_command = self.cmd_queue.get_nowait()
                except queue.Empty:
                    break

            try:
                # 2. Pack and Transmit
                packet = self.protocol.pack_command(
                    self.sequence_number,
                    self.last_command['flags'],
                    self.last_command['throttle'],
                    self.last_command['pitch'],
                    self.last_command['roll'],
                    self.last_command['yaw']
                )
                self.ser.write(packet)
                self.total_sent += 1
                
                # 3. Receive Telemetry
                tlm_data = self.ser.read(TLM_PACKET_SIZE)
                
                if len(tlm_data) == TLM_PACKET_SIZE:
                    parsed_tlm = self.protocol.unpack_telemetry(tlm_data)
                    
                    if parsed_tlm and parsed_tlm['seq'] == self.sequence_number:
                        # 4. Update Telemetry Queue (Keep only the latest for the GUI)
                        try:
                            # If the queue is full, remove the old item
                            if self.tlm_queue.full():
                                self.tlm_queue.get_nowait()
                            self.tlm_queue.put_nowait(parsed_tlm)
                        except (queue.Full, queue.Empty):
                            pass
                        
                        self.consecutive_drops = 0
                        self.total_received += 1
                    else:
                        # If sequence mismatch occurs, the buffer might be misaligned
                        self.register_drop("CRC/Sequence Mismatch")
                        # Optional: self.ser.reset_input_buffer() here only on mismatch
                else:
                    self.register_drop("Timeout")

            except serial.SerialException as e:
                print(f"Serial Port Error: {e}")
                self.register_drop("SerialException")
            except Exception as e:
                print(f"Unexpected Comms Error: {e}")
                self.register_drop("GeneralException")
            
            # 5. Increment sequence using bitwise AND for 0-255 rollover
            self.sequence_number = (self.sequence_number + 1) & 0xFF

            # 6. Precise Timing
            next_call += COMMS_PERIOD
            sleep_time = next_call - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_call = time.perf_counter()

    def stop(self):
        self.running = False
        if self.ser and self.ser.is_open:
            self.ser.close()