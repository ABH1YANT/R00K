"""
File: tests/test_keyboard.py
Summary: Visualizes keyboard-to-command mapping. Fixed attribute initialization.
"""
import sys
import os
import pygame

base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.append(base_dir)
sys.path.append(os.path.join(base_dir, 'src'))

from src.main import GroundStation

def test_keyboard():
    class KeyboardTester(GroundStation):
        def __init__(self):
            pygame.init()
            self.screen = pygame.display.set_mode((400, 400))
            pygame.display.set_caption("Keyboard Mapping Test")
            
            # Initialize all attributes used by process_keyboard()
            self.gs_state = 0 
            self.kb_throttle = 1000
            self.kb_pitch = 0
            self.kb_roll = 0
            self.kb_yaw = 0
            
            self.arm_timer = 0
            self.last_tlm = {'state': 0} 
            self.kill_latched = False

        def run(self):
            clock = pygame.time.Clock()
            font = pygame.font.SysFont("Consolas", 16)
            
            print("Testing Keyboard Mappings...")
            
            while True:
                for event in pygame.event.get():
                    if event.type == pygame.QUIT: return

                # This now has access to all initialized kb_ variables
                cmd = self.process_keyboard()
                
                self.screen.fill((20, 20, 20))
                y = 20
                
                # Display values
                display_data = list(cmd.items()) + [("GS_STATE", self.gs_state)]
                
                for k, v in display_data:
                    color = (0, 255, 0) if v != 0 and v != 1000 else (255, 255, 255)
                    txt = font.render(f"{str(k).upper()}: {v}", True, color)
                    self.screen.blit(txt, (20, y))
                    y += 35
                
                pygame.display.flip()
                clock.tick(60)

    tester = KeyboardTester()
    tester.run()

if __name__ == "__main__":
    test_keyboard()