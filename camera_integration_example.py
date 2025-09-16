#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
CameraAI Integration Example

This script demonstrates how to use the CameraAI class from camera_utils.py
to perform real-time person detection and distance measurement.

It simulates a simple vehicle safety system: it continuously checks for
people and prints a "STOP" message if anyone gets closer than a predefined
safety distance.
"""

import time
import sys
from pathlib import Path
import os
import argparse
import cv2
import numpy as np

# Add the current directory to the path to ensure camera_utils can be found
sys.path.append(str(Path(__file__).parent))

try:
    from camera_utils import CameraAI
except ImportError:
    print("\nError: Could not import CameraAI from camera_utils.py.")
    print("Please make sure 'camera_utils.py' is in the same directory as this script.\n")
    sys.exit(1)

# --- Parameters ---
# Safety distance in meters. If a person is detected closer than this,
# the system will trigger a "STOP" state.
PERSON_SAFETY_DISTANCE_M = 1.5
OBSTACLE_SAFETY_DISTANCE_M = 1.0

def main():
    """Main function to run the demonstration."""
    
    parser = argparse.ArgumentParser(description="CameraAI Integration Example with Visualization")
    parser.add_argument('--visualize', action='store_true', help="Enable real-time visualization of detections.")
    args = parser.parse_args()
    
    print("--- CameraAI Integration Example ---")
    
    # 1. Initialize and start the CameraAI service
    #    The model path is optional if it's in the default location '/root/yolov8n_npu.om'
    ai_camera = CameraAI()
    
    # The start() method handles camera and NPU initialization and
    # launches the background processing thread.
    if not ai_camera.start():
        print("\nFailed to start CameraAI service. Please check camera connection and logs. Exiting.")
        return

    print("\nCameraAI service is running. Starting main application loop...")
    print(f"Safety protocol: STOP if a person is detected within {PERSON_SAFETY_DISTANCE_M} meters.")
    print("Press Ctrl+C to exit.")

    try:
        # 2. Main loop of your application
        #    This simulates the main control logic of your bicycle project.
        while True:
            # Get data for visualization if needed.
            # The core safety logic now happens in the is_safe() call.
            if args.visualize:
                frame, heatmap, detections = ai_camera.get_latest_visuals_and_detections()
            else:
                frame, heatmap, detections = None, None, []

            # 3. Make decisions based on the comprehensive safety check
            if ai_camera.is_safe(person_safe_dist=PERSON_SAFETY_DISTANCE_M, obstacle_safe_dist=OBSTACLE_SAFETY_DISTANCE_M):
                # In a real application, you might command your motors to move here.
                print(f"\r\033[K[  OK  ] Path is clear. Proceeding...", end="")
            else:
                # In a real application, you would command your motors to stop here.
                print(f"\r\033[K[ !! STOP !! ] Obstacle or person detected too close.", end="")

            # 4. Display visualization if enabled
            if args.visualize and frame is not None and heatmap is not None:
                display_frame = frame.copy()
                if detections:
                    for person in detections:
                        box = person.get('box')
                        dist = person.get('distance_m', 0.0)
                        x, y, w, h = box

                        is_close = dist > 0.01 and dist < PERSON_SAFETY_DISTANCE_M
                        color = (0, 0, 255) if is_close else (0, 255, 0)
                        
                        cv2.rectangle(display_frame, (x, y), (x + w, y + h), color, 2)
                        
                        label = f"{dist:.2f}m"
                        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                        cv2.rectangle(display_frame, (x, y - 20), (x + tw, y), color, -1)
                        cv2.putText(display_frame, label, (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                
                # Combine color frame and depth heatmap for side-by-side display
                combined_display = np.hstack((display_frame, heatmap))
                cv2.imshow('Real-time Detection', combined_display)
                
                # Exit on 'q' key press
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    print("\n'q' pressed. Exiting.")
                    break
            
            # This sleep simulates the fixed frequency of a real control loop.
            time.sleep(0.1) 

    except KeyboardInterrupt:
        print("\n\nProgram interrupted by user. Shutting down...")
    finally:
        # 5. Cleanly stop the CameraAI service
        #    This is crucial to release the camera and NPU resources properly.
        ai_camera.stop()
        if args.visualize:
            cv2.destroyAllWindows()
        print("CameraAI service stopped.")

if __name__ == "__main__":
    # It's good practice to set the Ascend environment variables if they are not
    # already in the user's .bashrc or system profile.
    if 'ASCEND_AICPU_PATH' not in os.environ:
        print("Sourcing Ascend environment variables...")
        os.system('source /usr/local/Ascend/ascend-toolkit/set_env.sh')
        
    main()
