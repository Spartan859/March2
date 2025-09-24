#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Camera AI Utilities for RealSense D455 and YOLO NPU Acceleration

This module provides a high-level `CameraAI` class to simplify the integration
of AI-powered object detection (specifically for 'person') with depth sensing
capabilities of the Intel RealSense D455 camera on an Ascend NPU-equipped platform.

Key Features:
- Manages RealSense camera initialization for both color and depth streams.
- Handles alignment of depth frames to color frames for accurate distance mapping.
- Loads and runs a YOLOv8 NPU model (.om format) in a background thread.
- Provides a simple, thread-safe method to retrieve the latest detection results.
- Each detection result includes the bounding box and the distance to the object's center.
"""

import sys
import os
import threading
import time
import cv2
import numpy as np
from typing import Optional, Tuple, List

# Ensure acllite library is in the Python path
# You might need to adjust this path based on your installation
ACLLITE_PATH = "/usr/local/Ascend/thirdpart/aarch64/acllite"
if ACLLITE_PATH not in sys.path:
    sys.path.insert(0, ACLLITE_PATH)

try:
    import pyrealsense2 as rs
    from acllite_model import AclLiteModel
    from acllite_resource import AclLiteResource
except ImportError as e:
    print(f"Error importing required libraries: {e}")
    print("Please ensure pyrealsense2 and acllite are installed and configured correctly.")
    sys.exit(1)

# --- Constants ---
CLASS_NAMES = [
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus',
    'train', 'truck', 'boat', 'traffic light', 'fire hydrant',
    'stop sign', 'parking meter', 'bench', 'bird', 'cat', 'dog',
    'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra', 'giraffe',
    'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat',
    'baseball glove', 'skateboard', 'surfboard', 'tennis racket',
    'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl',
    'banana', 'apple', 'sandwich', 'orange', 'broccoli', 'carrot',
    'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop',
    'mouse', 'remote', 'keyboard', 'cell phone', 'microwave', 'oven',
    'toaster', 'sink', 'refrigerator', 'book', 'clock', 'vase',
    'scissors', 'teddy bear', 'hair drier', 'toothbrush'
]
PERSON_CLASS_ID = CLASS_NAMES.index('person')
MODEL_INPUT_WIDTH = 640
MODEL_INPUT_HEIGHT = 640

class CameraAI:
    """
    A class to manage RealSense camera, NPU-accelerated AI detection,
    and depth calculation in a separate thread.
    """
    def __init__(self, model_path: str = "/home/HwHiAiUser/yolov8n_npu.om", visualize: bool = False):
        """
        Initializes the CameraAI system.

        Args:
            model_path (str): Path to the .om NPU model file.
            visualize (bool): If True, enables generation of visualization data like heatmaps.
        """
        self._visualize = visualize
        self._model_path = model_path
        self._acl_resource = None
        self._model = None
        
        self._pipeline = None
        self._align = None
        
        self._detection_thread = None
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        
        # Shared data between threads
        self._latest_detections = []
        self._latest_color_frame = None
        self._latest_depth_frame = None
        self._latest_depth_heatmap = None
        self.is_running = False

        # Store preprocessing info for postprocessing
        self._ratio = (1.0, 1.0)
        self._paddings = (0.0, 0.0)

    def start(self) -> bool:
        """
        Initializes the camera and starts the background detection thread.
        NPU resources will be initialized within the background thread.

        Returns:
            bool: True if camera started successfully, False otherwise.
        """
        if self.is_running:
            print("CameraAI is already running.")
            return True
            
        print("Starting CameraAI service...")
        # NPU will be initialized in the background thread
        if not self._initialize_camera():
            return False
        
        self._stop_event.clear()
        self._detection_thread = threading.Thread(target=self._run_detection_loop, daemon=True)
        self._detection_thread.start()
        self.is_running = True
        print("✅ CameraAI service started successfully (NPU initializing in background).")
        return True

    def stop(self):
        """Stops the detection thread and releases all resources."""
        if not self.is_running:
            return
            
        print("Stopping CameraAI service...")
        self._stop_event.set()
        if self._detection_thread:
            self._detection_thread.join(timeout=5)
        
        if self._pipeline:
            try:
                self._pipeline.stop()
            except Exception as e:
                print(f"Error stopping RealSense pipeline: {e}")
                
        # NPU resources are released by AclLiteModel's __del__
        print("🧹 Resources cleaned up.")
        self.is_running = False

    def get_latest_person_detections(self) -> list[dict]:
        """
        Get the latest list of detected persons with their distances.
        This method is thread-safe.

        Returns:
            list[dict]: A list of dictionaries, where each dictionary
                        represents a detected person and contains:
                        {'box': [x, y, w, h], 'distance_m': float}
        """
        with self._lock:
            return self._latest_detections.copy()

    def get_latest_visuals_and_detections(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], List[dict]]:
        """
        Get the latest color frame, depth heatmap, and the list of detected persons.
        This method is thread-safe.

        Returns:
            A tuple containing:
                - The latest color frame as a numpy array, or None.
                - The latest depth heatmap as a numpy array, or None.
                - A list of person detection dictionaries.
        """
        with self._lock:
            return (
                self._latest_color_frame.copy() if self._latest_color_frame is not None else None,
                self._latest_depth_heatmap.copy() if self._latest_depth_heatmap is not None else None,
                self._latest_detections.copy()
            )

    def is_safe(self, person_safe_dist: float = 1.5, obstacle_safe_dist: float = 1.0, obstacle_threshold_ratio: float = 0.05) -> Tuple[bool, str]:
        """
        Performs a comprehensive safety check.

        Returns True only if all of these conditions are met:
        1. All detected persons are farther than `person_safe_dist`.
        2. The central area in front of the camera is clear of any obstacles
           closer than `obstacle_safe_dist`.

        This method is thread-safe.

        Args:
            person_safe_dist (float): The minimum safe distance for persons (meters).
            obstacle_safe_dist (float): The minimum safe distance for general obstacles (meters).
            obstacle_threshold_ratio (float): The percentage of pixels in the central
                                            area that must be close to trigger an
                                            obstacle warning. Defaults to 5%.

        Returns:
            Tuple[bool, str]: A tuple containing a boolean (True if safe) and a string message.
        """
        with self._lock:
            # Condition 0: Check if data is available
            if self._latest_depth_frame is None:
                return False, "警告：深度数据不可用"

            # Condition 1: Check for persons too close
            for person in self._latest_detections:
                dist = person.get('distance_m', 0.0)
                if 0.01 < dist < person_safe_dist:
                    return False, f"停止：检测到有人过近，距离 {dist:.2f} 米"

            # Condition 2: Check for general obstacles in front
            depth_frame = self._latest_depth_frame
            h, w = depth_frame.get_height(), depth_frame.get_width()
            
            # Define a Region of Interest (ROI) in the center-bottom of the view
            roi_x_start, roi_x_end = w // 4, w * 3 // 4
            roi_y_start, roi_y_end = h // 2, h
            
            roi = np.asanyarray(depth_frame.get_data())[roi_y_start:roi_y_end, roi_x_start:roi_x_end]
            
            # Find pixels in the ROI that are closer than the obstacle distance
            close_obstacle_pixels = roi[(roi < obstacle_safe_dist * 1000) & (roi > 10)] # Depth is in mm
            
            # If the number of close pixels exceeds a threshold, it's an obstacle
            roi_area = (roi_x_end - roi_x_start) * (roi_y_end - roi_y_start)
            if len(close_obstacle_pixels) > roi_area * obstacle_threshold_ratio:
                return False, "停止：检测到前方有障碍物"

            # If all checks pass, it's safe
            return True, "路径安全"

    #新增is_back方法
    def is_back(self, person_back_dist: float = 1.0) -> bool:
+        """
+        检测是否需要执行“后退”动作：
+        若任意检测到的 person 距离小于 person_back_dist，则返回 True，否则 False。
+        :param person_back_dist: 触发后退的距离阈值(米)
+        :return: bool -> True 需要后退 / False 不需要
+        """
+        with self._lock:
+            if self._latest_depth_frame is None:
+                return False
+            for person in self._latest_detections:
+                dist = person.get('distance_m', 0.0)
+                if 0.01 < dist < person_back_dist:
+                    return True
+            return False

    def _initialize_npu(self) -> bool:
        """Initializes ACL resources and loads the NPU model."""
        print("🧠 Initializing NPU resources and loading OM model...")
        try:
            self._acl_resource = AclLiteResource()
            self._acl_resource.init()
            self._model = AclLiteModel(self._model_path)
            print("✅ NPU model loaded successfully.")
            return True
        except Exception as e:
            print(f"❌ Failed to initialize NPU or load model: {e}")
            return False

    def _initialize_camera(self) -> bool:
        """Initializes the RealSense camera for color and depth streams."""
        print("📷 Initializing RealSense D455 camera...")
        try:
            self._pipeline = rs.pipeline()
            config = rs.config()
            # It's recommended to use the same resolution for color and depth
            # to simplify alignment and processing.
            # 优化：将分辨率从 640x480 降低到 424x240 以减少CPU负载
            config.enable_stream(rs.stream.depth, 424, 240, rs.format.z16, 30)
            config.enable_stream(rs.stream.color, 424, 240, rs.format.bgr8, 30)
            self._pipeline.start(config)
            
            # Create an alignment object (align depth to color)
            self._align = rs.align(rs.stream.color)
            
            # 优化：热力图功能已禁用，移除不再需要的 colorizer
            # self._colorizer = rs.colorizer()

            print("✅ RealSense camera initialized successfully.")
            return True
        except Exception as e:
            print(f"❌ Failed to initialize RealSense camera: {e}")
            return False

    def _run_detection_loop(self):
        """
        The main loop that runs in a background thread.
        It handles NPU initialization, frame grabbing, inference, and post-processing.
        """
        # Initialize NPU resources *within this thread* for context consistency.
        if not self._initialize_npu():
            print("❌ NPU initialization failed in the background thread. Thread will not run.")
            self.is_running = False  # Ensure the status reflects the failure
            return

        # 优化：移除基于计数器的“忙等待”式跳帧，改为在循环末尾使用 time.sleep()
        while not self._stop_event.is_set():
            try:
                # 1. Get Frames
                # wait_for_frames 会阻塞直到新的一帧可用
                frames = self._pipeline.wait_for_frames(timeout_ms=2000)
                if not frames:
                    # 如果超时，短暂休眠后重试
                    time.sleep(0.1)
                    continue
                
                aligned_frames = self._align.process(frames)
                depth_frame = aligned_frames.get_depth_frame()
                color_frame = aligned_frames.get_color_frame()
                
                if not depth_frame or not color_frame:
                    continue
                
                color_image = np.asanyarray(color_frame.get_data())
                
                # --- Optimization: Only generate heatmap if visualization is enabled ---
                # 优化：彻底移除热力图逻辑，不再生成占位符
                depth_heatmap = None
                # if self._visualize:
                #     if color_image is not None:
                #         depth_heatmap = np.zeros_like(color_image)

                # 2. Preprocess and Inference
                input_data = self._preprocess_frame(color_image)
                outputs = self._model.execute([input_data])
                
                # 3. Postprocess
                boxes, _, class_ids = self._postprocess_detections(outputs)

                # 4. Filter for 'person' and get distances
                person_detections = []
                for box, class_id in zip(boxes, class_ids):
                    if class_id == PERSON_CLASS_ID:
                        # Use a more robust method to get distance
                        distance = self._get_robust_distance(depth_frame, box)
                        
                        detection_info = {
                            'box': box,
                            'distance_m': round(distance, 2)
                        }
                        person_detections.append(detection_info)

                # 5. Update shared data
                with self._lock:
                    self._latest_detections = person_detections
                    self._latest_color_frame = color_image
                    self._latest_depth_frame = depth_frame # Store raw depth frame
                    self._latest_depth_heatmap = depth_heatmap

            except Exception as e:
                print(f"Error in detection loop: {e}")
                time.sleep(1)

            # 优化：采用“闹钟”模式，处理完一帧后，线程主动休眠1秒，彻底释放CPU
            time.sleep(1.0)

    def _get_robust_distance(self, depth_frame: rs.depth_frame, box: list) -> float:
        """
        Calculates a more robust distance by averaging depth from multiple points.

        Args:
            depth_frame: The aligned depth frame from the camera.
            box: The bounding box [x, y, w, h] of the detected object.

        Returns:
            The calculated average distance in meters, or 0.0 if no valid
            depth point is found.
        """
        try:
            x, y, w, h = box
            # 优化：只使用中心点进行距离测量，而不是5个点，以减少计算量
            center_x = x + w // 2
            center_y = y + h // 2

            frame_h, frame_w = depth_frame.get_height(), depth_frame.get_width()

            # 确保坐标在图像范围内
            px = max(0, min(center_x, frame_w - 1))
            py = max(0, min(center_y, frame_h - 1))
            
            dist = depth_frame.get_distance(px, py)
            
            # 过滤掉无效读数
            if 0.01 < dist < 20.0:
                return dist
            
            return 0.0
        except Exception:
            return 0.0

    def _preprocess_frame(self, frame: np.ndarray) -> np.ndarray:
        """Prepares a single frame for the YOLO model."""
        [height, width, _] = frame.shape
        r = min(MODEL_INPUT_HEIGHT / height, MODEL_INPUT_WIDTH / width)
        self._ratio = (r, r)
        new_unpad = (int(round(width * r)), int(round(height * r)))
        dw, dh = (MODEL_INPUT_WIDTH - new_unpad[0]) / 2, (MODEL_INPUT_HEIGHT - new_unpad[1]) / 2
        self._paddings = (dw, dh)
        
        if (width, height) != new_unpad:
            frame = cv2.resize(frame, new_unpad, interpolation=cv2.INTER_LINEAR)
            
        top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
        left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
        
        padded_frame = cv2.copyMakeBorder(frame, top, bottom, left, right, cv2.BORDER_CONSTANT, value=(114, 114, 114))
        
        image_data = np.transpose(padded_frame, (2, 0, 1))
        image_data = np.ascontiguousarray(image_data, dtype=np.float32)
        image_data /= 255.0
        
        return np.expand_dims(image_data, axis=0)

    def _postprocess_detections(self, outputs, conf_threshold=0.5, nms_threshold=0.4):
        """Processes the raw output from the YOLO model."""
        boxes, confidences, class_ids = [], [], []
        
        # This implementation is based on yolov8n_npu.om output.
        output_data = outputs[0]
        if output_data.shape[0] == 1:
             detections = np.squeeze(output_data)
        else:
             detections = output_data

        if detections.shape[0] == 84:
            detections = detections.T

        ratio_w, ratio_h = self._ratio
        pad_w, pad_h = self._paddings

        for detection in detections:
            scores = detection[4:]
            class_id = np.argmax(scores)
            confidence = scores[class_id]

            if confidence > conf_threshold:
                cx, cy, w, h = detection[:4]
                
                # Un-letterbox and scale back to original image coordinates
                x1 = int((cx - w/2 - pad_w) / ratio_w)
                y1 = int((cy - h/2 - pad_h) / ratio_h)
                box_w = int(w / ratio_w)
                box_h = int(h / ratio_h)

                boxes.append([x1, y1, box_w, box_h])
                confidences.append(float(confidence))
                class_ids.append(class_id)

        indices = cv2.dnn.NMSBoxes(boxes, confidences, conf_threshold, nms_threshold)

        final_boxes, final_confidences, final_class_ids = [], [], []
        if len(indices) > 0:
            for i in indices.flatten():
                final_boxes.append(boxes[i])
                final_confidences.append(confidences[i])
                final_class_ids.append(class_ids[i])
        
        return final_boxes, final_confidences, final_class_ids

    def __del__(self):
        """Ensures resources are released when the object is destroyed."""
        self.stop()
