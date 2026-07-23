"""
File: comms_worker.py
Summary: Background RS-485 thread with consistent drop tracking and link monitoring.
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
        self.sequence_number = 0
        self.consecutive_drops = 0
        self.total_dropped = 0

    @property
    def link_ok(self):
        # 20 consecutive drops at 20Hz = 1 second of silence
        return self.consecutive_drops < 20

    def register_drop(self):
        """Consistently update drop statistics."""
        self.consecutive_drops += 1
        self.total_dropped += 1

    def run(self):
        try:
            self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=RECEIVE_TIMEOUT)
        except Exception as e:
            print(f"Serial Connection Failed: {e}")
            self.running = False
            return

        while self.running:
            start_time = time.time()
            flight_state = None

            # Get the absolute latest command from the queue
            while True:
                try:
                    flight_state = self.cmd_queue.get_nowait()
                except queue.Empty:
                    break

            if flight_state:
                try:
                    packet = self.protocol.pack_command(
                        self.sequence_number,
                        flight_state['flags'],
                        flight_state['throttle'],
                        flight_state['pitch'],
                        flight_state['roll'],
                        flight_state['yaw']
                    )
                    self.ser.write(packet)
                    
                    tlm_data = self.ser.read(TLM_PACKET_SIZE)
                    if len(tlm_data) == TLM_PACKET_SIZE:
                        parsed_tlm = self.protocol.unpack_telemetry(tlm_data)
                        if parsed_tlm and parsed_tlm['seq'] == self.sequence_number:
                            self.tlm_queue.put(parsed_tlm)
                            self.consecutive_drops = 0 # Reset health counter on success
                        else:
                            self.register_drop() # CRC or Seq mismatch
                    else:
                        self.register_drop() # Timeout
                except Exception:
                    self.register_drop() # Serial/OS Error
                finally:
                    self.sequence_number = (self.sequence_number + 1) % 256

            elapsed = time.time() - start_time
            time.sleep(max(0, COMMS_PERIOD - elapsed))

    def stop(self):
        self.running = False
        if self.ser and self.ser.is_open:
            self.ser.close()