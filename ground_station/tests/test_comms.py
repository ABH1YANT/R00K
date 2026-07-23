"""
File: tests/test_comms.py
Summary: Tests the CommsThread in isolation and reports performance statistics.
"""
import sys
import os
import time
import queue

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.append(base_dir)
sys.path.append(os.path.join(base_dir, 'src'))

from src.comms_worker import CommsThread

def test_comms():
    cmd_q = queue.Queue()
    tlm_q = queue.Queue()
    
    worker = CommsThread(cmd_q, tlm_q)
    print("Starting CommsThread Test (Requires Fake MCU running on paired port)...")
    
    sent_count = 0
    received_count = 0
    test_start = time.time()
    
    worker.start()

    try:
        for i in range(100):
            # Push a dummy command
            cmd_q.put({"flags": 0, "throttle": 1000 + i, "pitch": 0, "roll": 0, "yaw": 0})
            sent_count += 1
            
            # Check for telemetry
            try:
                tlm = tlm_q.get(timeout=0.05)
                received_count += 1
                if i % 10 == 0:
                    print(f"Cycle {i}: Telemetry RX - VBat: {tlm['vbat']}V")
            except queue.Empty:
                pass
            
            time.sleep(0.05)
    finally:
        worker.stop()
        worker.join()
        
        # Performance Report
        duration = time.time() - test_start
        loss_pct = ((sent_count - received_count) / sent_count) * 100 if sent_count > 0 else 0
        avg_cycle = (duration / sent_count) * 1000 if sent_count > 0 else 0
        
        print("\n--- Comms Performance Report ---")
        print(f"Packets Sent:     {sent_count}")
        print(f"Packets Received: {received_count}")
        print(f"Packet Loss:      {loss_pct:.2f}%")
        print(f"Avg Cycle Time:   {avg_cycle:.2f} ms")
        print("--------------------------------\n")

if __name__ == "__main__":
    test_comms()