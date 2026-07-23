"""
File: tests/test_video.py
Summary: Verifies OpenCV capture with accurate FPS calculation.
"""
import cv2
import time

def test_video():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("Error: Could not open video device 0.")
        return

    print("Video Test Started. Press 'q' to exit.")
    
    # Initialize with current time to avoid first-frame FPS spike
    prev_time = time.time()
    
    while True:
        ret, frame = cap.read()
        if not ret:
            print("Failed to grab frame.")
            break

        # Calculate FPS accurately
        curr_time = time.time()
        delta = curr_time - prev_time
        fps = 1 / delta if delta > 0 else 0
        prev_time = curr_time

        # Overlay FPS on frame
        cv2.rectangle(frame, (5, 5), (150, 45), (0, 0, 0), -1)
        cv2.putText(frame, f"FPS: {fps:.1f}", (10, 32), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        
        cv2.imshow("EasyCap Test", frame)
        
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    test_video()