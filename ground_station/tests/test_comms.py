"""
File: tests/test_comms.py
Summary: Isolated performance test for CommsThread. 
         Simulates GUI behavior to benchmark link quality and latency.
"""
import sys
import os
import time
import queue

# Path setup to find src modules
base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.append(base_dir)

from src.comms_worker import CommsThread
from src.config import COMMS_PERIOD  # Import the synchronized period

def test_comms():
    # 1. Use maxsize=1 to match Ground Station behavior
    cmd_q = queue.Queue(maxsize=1)
    tlm_q = queue.Queue(maxsize=1)
    
    worker = CommsThread(cmd_q, tlm_q)
    print(f"Starting CommsThread Test at {1/COMMS_PERIOD:.1f} Hz...")
    print("Note: Requires a loopback or Fake MCU on the configured SERIAL_PORT.\n")
    
    test_start = time.perf_counter()
    worker.start()

    try:
        for i in range(100):
            # 2. Non-blocking "Drain-and-Fill" command update
            try:
                if cmd_q.full():
                    cmd_q.get_nowait()
                cmd_q.put_nowait({
                    "flags": 0, 
                    "throttle": 1000 + i, 
                    "pitch": 0, 
                    "roll": 0, 
                    "yaw": 0
                })
            except (queue.Full, queue.Empty):
                pass
            
            # 3. Check for telemetry with a timeout relative to the period
            # Using 2x COMMS_PERIOD to allow for OS scheduling jitter
            try:
                tlm = tlm_q.get(timeout=COMMS_PERIOD * 2)
                
                if i % 10 == 0:
                    # 4. Print detailed packet info (VBat converted from mV to V)
                    print(
                        f"Cycle {i:3d}: [RX OK] "
                        f"Seq={tlm['seq']:3d}  "
                        f"VBAT={tlm['vbat']/1000.0:.2f}V  "
                        f"State={tlm['state']}  "
                        f"Flags=0x{tlm['flags']:02X}"
                    )
            except queue.Empty:
                if i % 10 == 0:
                    print(f"Cycle {i:3d}: [RX TIMEOUT]")
            
            # 5. Use the config constant for the loop period
            time.sleep(COMMS_PERIOD)

    finally:
        print("\nStopping worker...")
        worker.stop()
        worker.join(timeout=1.0)
        
        # 6. Performance Report using Worker's internal statistics
        duration = time.perf_counter() - test_start
        avg_cycle = (duration / worker.total_sent) * 1000 if worker.total_sent > 0 else 0
        
        print("\n--- Comms Performance Report ---")
        print(f"Packets Sent:     {worker.total_sent}")
        print(f"Packets Received: {worker.total_received}")
        print(f"Packets Dropped:  {worker.total_drops}")
        print(f"Success Rate:     {worker.success_rate:.2f}%")
        print(f"Consecutive Loss: {worker.consecutive_drops}")
        print(f"Expected Cycle:   {COMMS_PERIOD * 1000:.2f} ms")
        print(f"Measured Cycle:   {avg_cycle:.2f} ms")
        print("--------------------------------\n")

if __name__ == "__main__":
    test_comms()