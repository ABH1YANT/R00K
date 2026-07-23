"""
File: tests/test_integration.py
Summary: Runs the full Ground Station application. 
         Connects to the Fake MCU for end-to-end verification.
"""
import sys
import os

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.append(base_dir)
sys.path.append(os.path.join(base_dir, 'src'))

from src.main import GroundStation

def run_integration():
    print("--- ROOK INTEGRATION TEST ---")
    print("Ensure Fake Flight Controller is running on the paired COM port.")
    
    # We simply instantiate the real GroundStation.
    # It will use the SERIAL_PORT defined in src/config.py.
    gs = GroundStation()
    gs.run()

if __name__ == "__main__":
    run_integration()