"""
File: main.py
Summary: Keyboard-controlled Ground Station. W/S=Throttle, Arrows=Pitch/Roll, A/D=Yaw.
"""
import pygame
import cv2
import time
import queue
from config import *
from comms_worker import CommsThread

class GroundStation:
    def __init__(self):
        pygame.init()
        self.screen = pygame.display.set_mode((800, 600))
        pygame.display.set_caption("Rook Ground Station - Keyboard Control")
        
        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            print("WARNING: Video Capture Device (EasyCap) not found!")

        self.cmd_queue = queue.Queue()
        self.tlm_queue = queue.Queue()
        self.comms = CommsThread(self.cmd_queue, self.tlm_queue)
        self.comms.start()
        
        self.gs_state = GS_UNARMED
        self.arm_timer = 0
        self.last_tlm = None
        self.last_tlm_time = 0
        self.kill_latched = False
        
        self.kb_throttle = 1000
        self.kb_pitch = 0
        self.kb_roll = 0
        self.kb_yaw = 0

    def process_keyboard(self):
        keys = pygame.key.get_pressed()
        
        # 1. Throttle (Incremental)
        if keys[pygame.K_w]:
            self.kb_throttle = min(2000, self.kb_throttle + THROTTLE_STEP)
        if keys[pygame.K_s]:
            self.kb_throttle = max(1000, self.kb_throttle - THROTTLE_STEP)

        # 2. Axes (Auto-centering)
        self.kb_pitch = 1000 if keys[pygame.K_UP] else (-1000 if keys[pygame.K_DOWN] else 0)
        self.kb_roll = -1000 if keys[pygame.K_LEFT] else (1000 if keys[pygame.K_RIGHT] else 0)
        self.kb_yaw = -1000 if keys[pygame.K_a] else (1000 if keys[pygame.K_d] else 0)

        # 3. Arming (Hold K and L)
        if keys[pygame.K_k] and keys[pygame.K_l]:
            if self.arm_timer == 0: self.arm_timer = time.time()
            if time.time() - self.arm_timer > ARM_HOLD_TIME:
                if self.gs_state == GS_UNARMED and self.last_tlm:
                    if self.last_tlm['state'] != STATE_KILL:
                        self.gs_state = GS_ARMED
        else:
            self.arm_timer = 0

        # 4. Kill Switch (Space)
        if keys[pygame.K_SPACE]:
            self.kill_latched = True

        flags = 0
        out_throttle = self.kb_throttle
        if self.kill_latched:
            self.gs_state = GS_ESTOP
            flags |= FLAG_KILL
        elif self.gs_state == GS_ARMED:
            flags |= FLAG_ARM
        else:
            out_throttle = 1000 

        return {
            "flags": flags, 
            "throttle": out_throttle, 
            "pitch": self.kb_pitch, 
            "roll": self.kb_roll, 
            "yaw": self.kb_yaw
        }

    def run(self):
        clock = pygame.time.Clock()
        try:
            while True:
                if any(event.type == pygame.QUIT for event in pygame.event.get()): break
                
                cmd = self.process_keyboard()
                self.cmd_queue.put(cmd)
                
                while not self.tlm_queue.empty():
                    self.last_tlm = self.tlm_queue.get_nowait()
                    self.last_tlm_time = time.time()

                ret, frame = self.cap.read()
                if ret:
                    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
                    frame = cv2.flip(frame, 0)
                    self.screen.blit(pygame.surfarray.make_surface(frame), (0,0))
                else:
                    self.screen.fill((30, 30, 30))

                self.draw_ui()
                pygame.display.flip()
                clock.tick(60)
        finally:
            self.comms.stop()
            self.comms.join(timeout=1.0)
            self.cap.release()
            pygame.quit()

    def draw_ui(self):
        font = pygame.font.SysFont("Consolas", 18)
        y = 10
        
        link_color = (0, 255, 0) if self.comms.link_ok else (255, 0, 0)
        gs_state_map = {GS_UNARMED: "UNARMED", GS_ARMED: "ARMED", GS_ESTOP: "E-STOP (LATCHED)"}
        mcu_state_map = {STATE_IDLE: "IDLE", STATE_ARMED: "ARMED", STATE_DESCENT: "DESCENT", STATE_KILL: "KILL"}

        lines = [
            (f"GS STATE:  {gs_state_map[self.gs_state]}", (255, 255, 255)),
            (f"LINK:      {'OK' if self.comms.link_ok else 'LOST'}", link_color),
            (f"THROTTLE:  {self.kb_throttle}", (255, 255, 255)),
            (f"DROPS:     {self.comms.total_dropped} (Consec: {self.comms.consecutive_drops})", (255, 255, 0))
        ]

        if self.last_tlm:
            f = self.last_tlm['flags']
            active_flags = []
            if f & FLAG_LOW_BATTERY: active_flags.append("LOW_BAT")
            if f & FLAG_IMU_FAULT:   active_flags.append("IMU_FAULT")
            if f & FLAG_COMM_WARN:   active_flags.append("COMM_WARN")
            flag_str = "|".join(active_flags) if active_flags else "NONE"

            lines.append((f"MCU STATE: {mcu_state_map.get(self.last_tlm['state'], 'UNKNOWN')}", (255, 255, 255)))
            lines.append((f"VBAT:      {self.last_tlm['vbat']:.2f}V", (255, 255, 255)))
            lines.append((f"MCU FLAGS: {flag_str}", (255, 100, 100) if f else (100, 255, 100)))

        for text, color in lines:
            self.screen.blit(font.render(text, True, color), (10, y))
            y += 22

if __name__ == "__main__":
    GroundStation().run()