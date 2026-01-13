# Light-SLAM

A lightweight, real-time monocular Visual Odometry system designed for educational purposes and practical applications. Optimized for performance on standard hardware with real-time system monitoring.

## Overview

Light-SLAM demonstrates the core concepts behind Simultaneous Localization and Mapping (SLAM) by tracking camera motion in real-time using only visual features. This implementation uses your computer's webcam to estimate the camera's 3D trajectory as you move it around.

**Key Features:**
- Real-time visual odometry using ORB features
- Optimized for smooth performance on standard hardware
- Live CPU and RAM monitoring with graphical display
- Educational code with comprehensive comments

## What is Visual Odometry?

Visual Odometry (VO) is the process of estimating the motion of a camera by analyzing the images it captures. It's like having the camera figure out where it's moving by "watching" the world change as it moves. This is a fundamental component of:

- **Autonomous vehicles** - Cars and drones that need to know where they are
- **Augmented Reality** - AR apps that overlay virtual objects on the real world
- **Robotics** - Robots navigating through environments
- **Virtual Reality** - VR headsets tracking your head movement

## How It Works

### The Pipeline

```
┌─────────────┐    ┌─────────────┐    ┌─────────────┐    ┌─────────────┐
│   Capture   │───▶│   Detect    │───▶│    Match    │───▶│   Estimate  │
│    Frame    │    │  Features   │    │  Features   │    │    Pose     │
└─────────────┘    └─────────────┘    └─────────────┘    └─────────────┘
                          │                  │                  │
                          ▼                  ▼                  ▼
                    ORB keypoints      Brute-Force        Essential
                    & descriptors        Matcher           Matrix
```

### Step-by-Step Explanation

1. **Frame Capture**: Grab a frame from the webcam and convert it to grayscale.

2. **Feature Detection**: Use ORB (Oriented FAST and Rotated BRIEF) to find distinctive points in the image. These are typically corners or blobs that are easy to recognize.

3. **Feature Description**: Compute a binary descriptor for each keypoint - a "fingerprint" that describes what the local image patch looks like.

4. **Feature Matching**: Compare descriptors between consecutive frames to find which points correspond to each other.

5. **Essential Matrix Computation**: Using the matched points and camera intrinsics, compute the Essential Matrix which encodes the geometric relationship between the two views.

6. **Pose Recovery**: Decompose the Essential Matrix to extract the rotation (R) and translation (t) between frames.

7. **Pose Accumulation**: Combine the relative motion with the previous pose to track cumulative movement.

## Performance Optimizations

This implementation includes several optimizations for real-time performance:

### Resolution Reduction
- Uses 320×240 instead of 640×480 (4× fewer pixels)
- Reduces processing time significantly with minimal impact on tracking quality

### Feature Limiting
- Detects only 400 features (instead of 1500+)
- Uses 4 pyramid levels instead of 8
- Higher FAST threshold filters out weak features

### Frame Skipping
- Processes every 2nd frame by default
- Maintains smooth visual feedback while reducing CPU load
- Configurable via `PROCESS_EVERY_N_FRAMES` variable

### Simplified Visualization
- Draws keypoints instead of full match lines
- Reduces rendering overhead significantly

### Expected Performance
| Hardware | Expected FPS | CPU Usage |
|----------|-------------|-----------|
| Modern laptop | 15-30 FPS | 20-40% |
| Older hardware | 10-15 FPS | 40-60% |
| Raspberry Pi 4 | 5-10 FPS | 60-80% |

## Visual Output

The application displays **three windows** for comprehensive visualization:

### Window 1: Light-SLAM (Main View)
- **Scaled-up display** (640×480) for clear visibility
- **Green circles**: Detected keypoints (features being tracked)
- **Orange lines**: Feature matches between frames
- **Position text**: Current X, Y, Z coordinates
- **Status indicator**: Green dot when actively tracking
- **Match/Inlier counts**: Quality metrics for tracking

### Window 2: Trajectory Map
- **Bird's-eye view** of your camera movement
- **Green dot**: Starting position
- **Red dot**: Current position
- **Colored path**: Your movement trail (older = darker)
- **Auto-scaling**: Adjusts to fit your entire trajectory
- **Live coordinates**: X, Y, Z position readout

### Window 3: System Monitor

The application includes a real-time system monitor window that displays:

- **CPU Usage** (green line): Shows the CPU percentage used by the SLAM process
- **RAM Usage** (blue line): Shows memory consumption in megabytes
- **FPS Indicator**: Current processing frame rate with color coding:
  - Green: ≥15 FPS (good)
  - Orange: 10-15 FPS (acceptable)
  - Red: <10 FPS (may need optimization)

The monitor uses a rolling 100-sample history, giving you visibility into resource usage trends over time.

## Requirements

- Python 3.8+
- OpenCV 4.x
- NumPy
- psutil (for system monitoring)
- A webcam

## Installation

1. Clone the repository:
```bash
git clone https://github.com/your-repo/light-slam.git
cd light-slam
```

2. Create a virtual environment (recommended):
```bash
python3 -m venv myenv
source myenv/bin/activate  # On Windows: myenv\Scripts\activate
```

3. Install dependencies:
```bash
pip install -r requirements.txt
```

## Usage

Simply run the main script:

```bash
python light-slam.py
```

### Windows

Three windows will open:
1. **Light-SLAM**: Main camera view with keypoints, matches, and position overlay (scaled 2×)
2. **Trajectory**: Bird's-eye view map showing your camera's movement path
3. **System Monitor**: Real-time CPU and RAM usage graphs

### Controls

- **Q**: Quit the application

### Configuration

You can adjust these parameters in the code for your specific needs:

```python
# Capture resolution (lower = faster processing)
CAPTURE_WIDTH = 320
CAPTURE_HEIGHT = 240

# Display scaling (2 = display at 640x480)
DISPLAY_SCALE = 2

# Frame skipping (higher = less CPU, choppier tracking)
PROCESS_EVERY_N_FRAMES = 2

# Feature detection (fewer = faster)
orb = cv2.ORB_create(nfeatures=400, ...)

# Match filtering
MATCH_DISTANCE_THRESHOLD = 65
MAX_MATCHES = 80
```

### Tips for Best Results

1. **Good Lighting**: Ensure adequate, even lighting for better feature detection.

2. **Textured Surfaces**: Point the camera at scenes with lots of texture (patterns, objects, furniture). Blank walls don't have enough features.

3. **Smooth Movement**: Move the camera smoothly. Rapid, jerky movements can cause motion blur and feature tracking failures.

4. **Camera Calibration**: For more accurate results, calibrate your specific camera and update the intrinsic parameters in the code.

## Understanding the Output

### Main Window (Light-SLAM)
- **Green circles**: Detected keypoints (features)
- **Orange lines**: Matches between consecutive frames
- **Position text**: Current estimated X, Y, Z coordinates
- **Match/Inlier count**: Quality of tracking
- **Green dot (top-right)**: Indicates active tracking

### Trajectory Map
- **Path visualization**: See where your camera has moved
- **Green dot**: Where you started
- **Red dot**: Where you are now
- **Gradient trail**: Your movement history

### System Monitor
- **Green line**: CPU usage over time
- **Blue line**: RAM usage over time
- **FPS**: Current processing rate

### Important Limitations

**Scale Ambiguity**: This is monocular (single camera) visual odometry, which means the translation is estimated up to an unknown scale. The distances shown are in arbitrary units, not meters. To get metric scale, you would need:
- Stereo cameras
- An IMU (Inertial Measurement Unit)
- Known landmark sizes

**Drift**: Without loop closure and bundle adjustment, errors accumulate over time. This is visual odometry, not full SLAM.

## Mobile Deployment Considerations

While this implementation is optimized for desktop use, here are considerations for mobile deployment:

### Challenges
- Mobile CPUs are less powerful than desktop CPUs
- Battery consumption is a concern
- Camera APIs differ across platforms

### Recommendations for Mobile
1. **Use native frameworks**: ARKit (iOS) or ARCore (Android) provide hardware-accelerated SLAM
2. **Consider optical flow**: `cv2.calcOpticalFlowPyrLK()` is faster than feature matching
3. **Reduce resolution further**: 160×120 may be necessary
4. **Use GPU acceleration**: OpenCV's CUDA or OpenCL backends if available

## Code Structure

```
light-slam/
├── light-slam.py      # Main visual odometry implementation
├── requirements.txt   # Python dependencies
├── README.md          # This file
└── myenv/             # Virtual environment (created by you)
```

### Key Components

- **SystemMonitor class**: Handles CPU/RAM monitoring and visualization
- **TrajectoryVisualizer class**: Renders bird's-eye view of camera movement path
- **Camera intrinsics setup**: Defines camera parameters
- **ORB feature detector**: Finds and describes keypoints
- **Main processing loop**: Implements the VO pipeline
- **Display scaling**: Captures at 320×240 but displays at 640×480 for visibility

## Technical Details

### Camera Intrinsics

The intrinsic matrix K contains:
- **Focal length (fx, fy)**: How "zoomed in" the camera is (in pixels)
- **Principal point (cx, cy)**: Where the optical axis intersects the image plane

Default values are approximations for a typical webcam at 320×240 resolution. For best results, calibrate your camera using OpenCV's camera calibration tools with a checkerboard pattern.

### Feature Detection: ORB

ORB combines:
- **FAST** keypoint detector (finds corners quickly)
- **BRIEF** descriptor (compact binary description)
- **Rotation invariance** via oriented FAST
- **Scale invariance** via image pyramids

### Essential Matrix

The Essential Matrix E relates corresponding points between two calibrated cameras:

```
x₂ᵀ · E · x₁ = 0
```

Where x₁ and x₂ are normalized image coordinates of corresponding points.

### RANSAC

Random Sample Consensus is used to robustly estimate the Essential Matrix despite outlier matches (wrong correspondences).

## Extending This Project

Ideas for building upon this foundation:

1. **Add a 2D/3D Trajectory Plot**: Use matplotlib to visualize the camera path in real-time.

2. **Implement Keyframe Selection**: Only use important frames for better efficiency and accuracy.

3. **Add Map Points**: Triangulate 3D points and maintain a sparse map.

4. **Loop Closure**: Detect when you've returned to a previously visited location.

5. **Bundle Adjustment**: Optimize all poses and map points jointly.

6. **Scale Recovery**: Add IMU integration or stereo cameras for metric scale.

7. **GPU Acceleration**: Use OpenCV's CUDA backend for faster processing.

## Troubleshooting

**"Low features - need more texture"**
- Point the camera at a more textured scene
- Improve lighting conditions
- Check that the camera is working properly

**"Low matches"**
- Move the camera more slowly
- Ensure good lighting
- Check for motion blur

**High CPU usage**
- Increase `PROCESS_EVERY_N_FRAMES` value
- Reduce `nfeatures` in ORB configuration
- Lower the resolution further

**Camera not opening**
- Check if another application is using the webcam
- Try a different camera index in the code (change `VideoCapture(0)` to `VideoCapture(1)`)

**Drift in position estimates**
- This is expected behavior for monocular VO
- Moving slowly helps reduce drift
- Would need full SLAM with loop closure to fix

## References & Further Reading

1. Hartley, R., & Zisserman, A. (2004). *Multiple View Geometry in Computer Vision*
2. Scaramuzza, D., & Fraundorfer, F. (2011). Visual Odometry: Part I & II. *IEEE Robotics & Automation Magazine*
3. Mur-Artal, R., et al. (2015). ORB-SLAM: A Versatile and Accurate Monocular SLAM System. *IEEE Transactions on Robotics*
4. Rublee, E., et al. (2011). ORB: An efficient alternative to SIFT or SURF. *IEEE ICCV*

## License

Copyright © 2026 3S Holding OÜ, Tartu, Estonia

**All Rights Reserved.**

Author: Prof. Shahab Anbarjafari  
Contact: shb@3sholding.com

This software is proprietary. No part of this software may be reproduced, distributed, or transmitted in any form or by any means without the prior written permission of 3S Holding OÜ.
