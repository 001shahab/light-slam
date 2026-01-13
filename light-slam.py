"""
Light-SLAM: A Real-Time Monocular Visual Odometry System
=========================================================

Copyright (c) 2026 3S Holding OÜ, Tartu, Estonia
Author: Prof. Shahab Anbarjafari (shb@3sholding.com)
All Rights Reserved.

This implementation demonstrates the fundamental concepts of visual odometry,
which forms the backbone of SLAM (Simultaneous Localization and Mapping) systems.

I've designed this code to be educational - walking you through each step of
how a camera can estimate its own motion in 3D space by analyzing visual features
across consecutive frames.

This version is optimized for real-time performance on standard hardware,
with clear visualization of the tracking results.
"""

import cv2
import numpy as np
import psutil
import time
from collections import deque

# =============================================================================
# DISPLAY CONFIGURATION
# =============================================================================
#
# I'm using a small capture resolution for fast processing, but scaling up
# the display so everything is clearly visible. This gives us the best of
# both worlds: efficient processing AND readable visualization.

CAPTURE_WIDTH = 320
CAPTURE_HEIGHT = 240
DISPLAY_SCALE = 2  # Scale up display by 2x for visibility
DISPLAY_WIDTH = CAPTURE_WIDTH * DISPLAY_SCALE
DISPLAY_HEIGHT = CAPTURE_HEIGHT * DISPLAY_SCALE

# =============================================================================
# SYSTEM MONITOR CLASS
# =============================================================================

class SystemMonitor:
    """
    A lightweight system resource monitor that tracks CPU and RAM usage
    and renders them as a graphical display.
    """
    
    def __init__(self, history_length=100, width=300, height=150):
        self.history_length = history_length
        self.width = width
        self.height = height
        
        self.cpu_history = deque(maxlen=history_length)
        self.ram_history = deque(maxlen=history_length)
        self.fps_history = deque(maxlen=30)
        
        self.last_update_time = time.time()
        self.process = psutil.Process()
        
        # Initialize with zeros
        for _ in range(history_length):
            self.cpu_history.append(0)
            self.ram_history.append(0)
    
    def update(self):
        cpu_percent = self.process.cpu_percent(interval=None)
        memory_info = self.process.memory_info()
        ram_mb = memory_info.rss / (1024 * 1024)
        
        self.cpu_history.append(cpu_percent)
        self.ram_history.append(ram_mb)
        
        current_time = time.time()
        fps = 1.0 / max(current_time - self.last_update_time, 0.001)
        self.fps_history.append(fps)
        self.last_update_time = current_time
        
        return cpu_percent, ram_mb, np.mean(self.fps_history)
    
    def render(self):
        img = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        img[:] = (30, 30, 30)
        
        current_cpu = self.cpu_history[-1] if self.cpu_history else 0
        current_ram = self.ram_history[-1] if self.ram_history else 0
        avg_fps = np.mean(self.fps_history) if self.fps_history else 0
        
        # Graph area
        graph_left, graph_right = 50, self.width - 10
        graph_top, graph_bottom = 35, self.height - 25
        graph_width = graph_right - graph_left
        graph_height = graph_bottom - graph_top
        
        cv2.rectangle(img, (graph_left, graph_top), (graph_right, graph_bottom), (80, 80, 80), 1)
        
        # CPU line (green)
        cpu_max = max(max(self.cpu_history), 100)
        cpu_points = []
        for i, cpu in enumerate(self.cpu_history):
            x = int(graph_left + (i / self.history_length) * graph_width)
            y = int(graph_bottom - (cpu / cpu_max) * graph_height)
            cpu_points.append((x, y))
        
        if len(cpu_points) > 1:
            for i in range(len(cpu_points) - 1):
                cv2.line(img, cpu_points[i], cpu_points[i + 1], (0, 255, 100), 2)
        
        # RAM line (blue)
        ram_max = max(max(self.ram_history), 100)
        ram_points = []
        for i, ram in enumerate(self.ram_history):
            x = int(graph_left + (i / self.history_length) * graph_width)
            y = int(graph_bottom - (ram / ram_max) * graph_height)
            ram_points.append((x, y))
        
        if len(ram_points) > 1:
            for i in range(len(ram_points) - 1):
                cv2.line(img, ram_points[i], ram_points[i + 1], (255, 150, 50), 2)
        
        # Labels
        cv2.putText(img, "System Monitor", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        
        fps_color = (0, 255, 0) if avg_fps >= 15 else (0, 165, 255) if avg_fps >= 10 else (0, 0, 255)
        cv2.putText(img, f"FPS:{avg_fps:.0f}", (self.width - 60, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.4, fps_color, 1)
        
        cv2.circle(img, (graph_left, self.height - 12), 4, (0, 255, 100), -1)
        cv2.putText(img, f"CPU:{current_cpu:.0f}%", (graph_left + 10, self.height - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 100), 1)
        
        cv2.circle(img, (graph_left + 90, self.height - 12), 4, (255, 150, 50), -1)
        cv2.putText(img, f"RAM:{current_ram:.0f}MB", (graph_left + 100, self.height - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 150, 50), 1)
        
        return img


# =============================================================================
# TRAJECTORY VISUALIZER CLASS
# =============================================================================
#
# I've created a dedicated class to visualize the camera's trajectory in 2D.
# This gives a bird's-eye view of where the camera has moved, making it much
# easier to understand what the visual odometry is actually doing.

class TrajectoryVisualizer:
    """
    Renders a top-down view of the camera trajectory.
    
    I project the 3D trajectory onto a 2D plane (X-Z view, looking down from above)
    which is the most intuitive way to visualize camera movement in a room.
    """
    
    def __init__(self, width=300, height=300):
        self.width = width
        self.height = height
        self.trajectory_points = []
        self.scale = 20  # Pixels per unit distance (auto-adjusts)
        self.center_offset = np.array([width // 2, height // 2])
    
    def add_point(self, position):
        """Add a new position to the trajectory."""
        # I use X and Z for the 2D plot (bird's eye view)
        self.trajectory_points.append((position[0], position[2]))
    
    def render(self, current_position):
        """
        Render the trajectory visualization.
        
        I draw the path as a colored line, with the current position highlighted.
        The view auto-scales to fit the entire trajectory.
        """
        img = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        img[:] = (25, 25, 35)  # Dark background
        
        if len(self.trajectory_points) < 2:
            cv2.putText(img, "Move camera to", (50, self.height//2 - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (100, 100, 100), 1)
            cv2.putText(img, "see trajectory", (55, self.height//2 + 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (100, 100, 100), 1)
            cv2.putText(img, "Trajectory Map", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
            return img
        
        # Calculate bounds and auto-scale
        points = np.array(self.trajectory_points)
        min_vals = points.min(axis=0)
        max_vals = points.max(axis=0)
        ranges = max_vals - min_vals
        max_range = max(ranges[0], ranges[1], 1)  # Avoid division by zero
        
        # Calculate scale to fit trajectory with padding
        padding = 40
        available_size = min(self.width, self.height) - 2 * padding
        self.scale = available_size / max_range if max_range > 0 else 20
        
        # Calculate center offset to center the trajectory
        center = (min_vals + max_vals) / 2
        
        def world_to_screen(x, z):
            """Convert world coordinates to screen coordinates."""
            sx = int(self.width // 2 + (x - center[0]) * self.scale)
            sy = int(self.height // 2 - (z - center[1]) * self.scale)  # Flip Y for screen coords
            return (sx, sy)
        
        # Draw grid
        grid_color = (50, 50, 50)
        for i in range(0, self.width, 50):
            cv2.line(img, (i, 0), (i, self.height), grid_color, 1)
        for i in range(0, self.height, 50):
            cv2.line(img, (0, i), (self.width, i), grid_color, 1)
        
        # Draw trajectory line with gradient color (older = darker)
        for i in range(1, len(self.trajectory_points)):
            # Color gradient from dark blue to bright cyan
            t = i / len(self.trajectory_points)
            color = (int(100 + 155 * t), int(150 + 105 * t), int(50 + 50 * t))
            
            pt1 = world_to_screen(*self.trajectory_points[i - 1])
            pt2 = world_to_screen(*self.trajectory_points[i])
            
            # Clip to image bounds
            pt1 = (max(0, min(self.width-1, pt1[0])), max(0, min(self.height-1, pt1[1])))
            pt2 = (max(0, min(self.width-1, pt2[0])), max(0, min(self.height-1, pt2[1])))
            
            cv2.line(img, pt1, pt2, color, 2)
        
        # Draw start point (green)
        start_pt = world_to_screen(*self.trajectory_points[0])
        start_pt = (max(5, min(self.width-5, start_pt[0])), max(5, min(self.height-5, start_pt[1])))
        cv2.circle(img, start_pt, 8, (0, 200, 0), -1)
        cv2.circle(img, start_pt, 8, (0, 255, 0), 2)
        
        # Draw current position (red with direction indicator)
        curr_pt = world_to_screen(current_position[0], current_position[2])
        curr_pt = (max(10, min(self.width-10, curr_pt[0])), max(10, min(self.height-10, curr_pt[1])))
        cv2.circle(img, curr_pt, 10, (0, 0, 200), -1)
        cv2.circle(img, curr_pt, 10, (0, 0, 255), 2)
        
        # Draw title and position info
        cv2.putText(img, "Trajectory Map (Top View)", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        
        # Position readout
        cv2.putText(img, f"X:{current_position[0]:+.2f}", (10, self.height - 45),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 200, 255), 1)
        cv2.putText(img, f"Y:{current_position[1]:+.2f}", (10, self.height - 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 255, 150), 1)
        cv2.putText(img, f"Z:{current_position[2]:+.2f}", (10, self.height - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 150, 150), 1)
        
        # Legend
        cv2.circle(img, (self.width - 70, self.height - 35), 5, (0, 200, 0), -1)
        cv2.putText(img, "Start", (self.width - 60, self.height - 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (150, 150, 150), 1)
        cv2.circle(img, (self.width - 70, self.height - 15), 5, (0, 0, 200), -1)
        cv2.putText(img, "Now", (self.width - 60, self.height - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (150, 150, 150), 1)
        
        return img


# =============================================================================
# CAMERA INTRINSICS SETUP
# =============================================================================

focal_length = 300.0
cx, cy = CAPTURE_WIDTH // 2, CAPTURE_HEIGHT // 2

K = np.array([
    [focal_length, 0, cx],
    [0, focal_length, cy],
    [0, 0, 1]
], dtype=np.float64)

print("Light-SLAM: Visual Odometry with Live Visualization")
print("=" * 50)
print(f"Capture: {CAPTURE_WIDTH}x{CAPTURE_HEIGHT} | Display: {DISPLAY_WIDTH}x{DISPLAY_HEIGHT}")
print()

# =============================================================================
# FEATURE DETECTOR INITIALIZATION
# =============================================================================

orb = cv2.ORB_create(
    nfeatures=400,
    scaleFactor=1.2,
    nlevels=4,
    edgeThreshold=31,
    firstLevel=0,
    WTA_K=2,
    scoreType=cv2.ORB_HARRIS_SCORE,
    patchSize=31,
    fastThreshold=25
)

bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)

print("Feature detector: ORB (400 features)")
print("Feature matcher: Brute-Force Hamming")
print()

# =============================================================================
# FRAME SKIPPING
# =============================================================================

PROCESS_EVERY_N_FRAMES = 2

# =============================================================================
# CAMERA INITIALIZATION
# =============================================================================

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAPTURE_WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAPTURE_HEIGHT)
cap.set(cv2.CAP_PROP_FPS, 30)

if not cap.isOpened():
    print("Error: Could not open camera!")
    exit(1)

print("Camera initialized")
print()

# =============================================================================
# STATE VARIABLES
# =============================================================================

prev_gray = None
prev_kp = None
prev_desc = None

current_pose = np.eye(4)
current_position = np.zeros(3)

# Statistics
frame_count = 0
processed_frames = 0
successful_poses = 0
last_good_matches = 0
last_inliers = 0

# Initialize visualizers
monitor = SystemMonitor(history_length=100, width=300, height=150)
trajectory_viz = TrajectoryVisualizer(width=300, height=300)
trajectory_viz.add_point(np.zeros(3))  # Starting point

monitor.process.cpu_percent()  # Initialize CPU reading

# Store last processed display frame for showing on skipped frames
last_display_frame = None
last_keypoints = []

print("=" * 50)
print("Starting Visual Odometry")
print("Press 'Q' to quit")
print()
print("TIP: Point camera at textured surfaces and move slowly!")
print("=" * 50)
print()

# =============================================================================
# MATCHING PARAMETERS
# =============================================================================

MATCH_DISTANCE_THRESHOLD = 65
MAX_MATCHES = 80
MIN_MATCHES_REQUIRED = 8

# =============================================================================
# MAIN LOOP
# =============================================================================

while True:
    ret, frame = cap.read()
    if not ret:
        break
    
    frame_count += 1
    
    # Update system monitor
    cpu, ram, fps = monitor.update()
    
    # -------------------------------------------------------------------------
    # Frame skipping - but keep showing last processed visualization
    # -------------------------------------------------------------------------
    
    if frame_count % PROCESS_EVERY_N_FRAMES != 0:
        # Scale up frame for display
        display = cv2.resize(frame, (DISPLAY_WIDTH, DISPLAY_HEIGHT), interpolation=cv2.INTER_LINEAR)
        
        # Draw last known keypoints (if any)
        if last_keypoints:
            for kp in last_keypoints[:50]:
                pt = (int(kp.pt[0] * DISPLAY_SCALE), int(kp.pt[1] * DISPLAY_SCALE))
                cv2.circle(display, pt, 4, (0, 255, 0), 1)
        
        # Show last known position
        cv2.putText(display, f"Position: X={current_position[0]:.2f} Y={current_position[1]:.2f} Z={current_position[2]:.2f}",
                    (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(display, f"Matches: {last_good_matches} | Inliers: {last_inliers} | Frame: {frame_count}",
                    (15, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 200), 1)
        
        cv2.imshow('Light-SLAM', display)
        cv2.imshow('System Monitor', monitor.render())
        cv2.imshow('Trajectory', trajectory_viz.render(current_position))
        
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
        continue
    
    processed_frames += 1
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    
    # -------------------------------------------------------------------------
    # Feature detection
    # -------------------------------------------------------------------------
    
    kp, desc = orb.detectAndCompute(gray, None)
    last_keypoints = kp if kp else []
    
    # Scale up frame for display
    display = cv2.resize(frame, (DISPLAY_WIDTH, DISPLAY_HEIGHT), interpolation=cv2.INTER_LINEAR)
    
    if desc is None or len(kp) < MIN_MATCHES_REQUIRED:
        cv2.putText(display, "LOW FEATURES - Point at textured surface!", (15, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        cv2.imshow('Light-SLAM', display)
        cv2.imshow('System Monitor', monitor.render())
        cv2.imshow('Trajectory', trajectory_viz.render(current_position))
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
        continue
    
    # Draw keypoints on display
    for keypoint in kp[:80]:
        pt = (int(keypoint.pt[0] * DISPLAY_SCALE), int(keypoint.pt[1] * DISPLAY_SCALE))
        cv2.circle(display, pt, 5, (0, 255, 0), 2)
    
    # -------------------------------------------------------------------------
    # First frame initialization
    # -------------------------------------------------------------------------
    
    if prev_gray is None:
        prev_gray = gray
        prev_kp = kp
        prev_desc = desc
        
        cv2.putText(display, "REFERENCE FRAME SET", (15, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.putText(display, f"Keypoints: {len(kp)}", (15, 65),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 200), 1)
        print(f"Reference frame set with {len(kp)} keypoints")
        
        cv2.imshow('Light-SLAM', display)
        cv2.imshow('System Monitor', monitor.render())
        cv2.imshow('Trajectory', trajectory_viz.render(current_position))
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
        continue
    
    # -------------------------------------------------------------------------
    # Feature matching
    # -------------------------------------------------------------------------
    
    matches = bf.match(prev_desc, desc)
    matches = sorted(matches, key=lambda x: x.distance)
    good_matches = [m for m in matches if m.distance < MATCH_DISTANCE_THRESHOLD][:MAX_MATCHES]
    last_good_matches = len(good_matches)
    
    if len(good_matches) < MIN_MATCHES_REQUIRED:
        cv2.putText(display, f"LOW MATCHES ({len(good_matches)}) - Move slower!", (15, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
        prev_gray = gray
        prev_kp = kp
        prev_desc = desc
        cv2.imshow('Light-SLAM', display)
        cv2.imshow('System Monitor', monitor.render())
        cv2.imshow('Trajectory', trajectory_viz.render(current_position))
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
        continue
    
    # Draw match lines (top matches only for clarity)
    for m in good_matches[:30]:
        pt1 = prev_kp[m.queryIdx].pt
        pt2 = kp[m.trainIdx].pt
        pt1_scaled = (int(pt1[0] * DISPLAY_SCALE), int(pt1[1] * DISPLAY_SCALE))
        pt2_scaled = (int(pt2[0] * DISPLAY_SCALE), int(pt2[1] * DISPLAY_SCALE))
        cv2.line(display, pt1_scaled, pt2_scaled, (255, 100, 0), 1)
    
    pts1 = np.float32([prev_kp[m.queryIdx].pt for m in good_matches])
    pts2 = np.float32([kp[m.trainIdx].pt for m in good_matches])
    
    # -------------------------------------------------------------------------
    # Essential Matrix computation
    # -------------------------------------------------------------------------
    
    E, mask = cv2.findEssentialMat(pts1, pts2, K, method=cv2.RANSAC, prob=0.999, threshold=1.0)
    
    if E is None:
        prev_gray = gray
        prev_kp = kp
        prev_desc = desc
        cv2.imshow('Light-SLAM', display)
        cv2.imshow('System Monitor', monitor.render())
        cv2.imshow('Trajectory', trajectory_viz.render(current_position))
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
        continue
    
    if E.shape != (3, 3):
        E = E[:3, :3]
    
    # -------------------------------------------------------------------------
    # Pose recovery
    # -------------------------------------------------------------------------
    
    num_inliers, R, t, pose_mask = cv2.recoverPose(E, pts1, pts2, K, mask=mask)
    last_inliers = num_inliers
    
    if num_inliers < 5:
        prev_gray = gray
        prev_kp = kp
        prev_desc = desc
        cv2.imshow('Light-SLAM', display)
        cv2.imshow('System Monitor', monitor.render())
        cv2.imshow('Trajectory', trajectory_viz.render(current_position))
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
        continue
    
    # -------------------------------------------------------------------------
    # Pose accumulation
    # -------------------------------------------------------------------------
    
    relative_transform = np.eye(4)
    relative_transform[:3, :3] = R
    relative_transform[:3, 3] = t.ravel()
    
    current_pose = current_pose @ np.linalg.inv(relative_transform)
    current_position = current_pose[:3, 3].copy()
    
    trajectory_viz.add_point(current_position)
    successful_poses += 1
    
    # -------------------------------------------------------------------------
    # Display with status overlay
    # -------------------------------------------------------------------------
    
    # Position overlay (large and visible)
    cv2.putText(display, f"Position: X={current_position[0]:.2f} Y={current_position[1]:.2f} Z={current_position[2]:.2f}",
                (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    cv2.putText(display, f"Matches: {len(good_matches)} | Inliers: {num_inliers} | Frame: {processed_frames}",
                (15, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 200), 1)
    
    # Status indicator
    cv2.circle(display, (DISPLAY_WIDTH - 25, 25), 12, (0, 200, 0), -1)
    cv2.putText(display, "TRACKING", (DISPLAY_WIDTH - 100, 55),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 200, 0), 1)
    
    cv2.imshow('Light-SLAM', display)
    cv2.imshow('System Monitor', monitor.render())
    cv2.imshow('Trajectory', trajectory_viz.render(current_position))
    
    # Update state
    prev_gray = gray
    prev_kp = kp
    prev_desc = desc
    
    # Periodic console output
    if processed_frames % 50 == 0:
        print(f"Frame {processed_frames:4d} | Pos: ({current_position[0]:+7.2f}, {current_position[1]:+7.2f}, {current_position[2]:+7.2f}) | CPU: {cpu:.0f}%")
    
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# =============================================================================
# CLEANUP
# =============================================================================

cap.release()
cv2.destroyAllWindows()

print()
print("=" * 50)
print("Session Complete")
print("=" * 50)
print(f"Frames processed: {processed_frames}")
print(f"Successful poses: {successful_poses}")

if trajectory_viz.trajectory_points:
    print(f"Final position: ({current_position[0]:.2f}, {current_position[1]:.2f}, {current_position[2]:.2f})")
    
    # Calculate total distance
    points = trajectory_viz.trajectory_points
    total_dist = sum(
        np.sqrt((points[i][0] - points[i-1][0])**2 + (points[i][1] - points[i-1][1])**2)
        for i in range(1, len(points))
    )
    print(f"Total distance: {total_dist:.2f} units")

print()
print("Note: Distances are in arbitrary units (monocular scale ambiguity)")
