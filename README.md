# Robot SLAM Simulator

A simple 2D robot SLAM (Simultaneous Localisation and Mapping) demo built with **Python** and **Pygame**.  
The robot navigates along user-defined waypoints while estimating its position and the location of landmarks using a basic SLAM algorithm.

---

## Features
- Interactive path setup: click to place waypoints before starting.
- Robot simulation with motion and sensor noise.
- Landmark detection and incremental SLAM updates.
- Adjustable noise levels using sliders:
  - Motion noise
  - Sensor noise
- Visualization:
  - Blue robot - ground-truth position
  - Red robot - estimated position
  - Black dots - true landmarks
  - Red crosses - estimated landmarks
  - Paths drawn for both true and estimated trajectories

---

## Requirements
- Python 3.8+
- [Pygame](https://www.pygame.org/)

Install dependencies with:
```bash
pip install pygame
```
---

## Usage
Run the simulator with:
```bash
python slam.py
```

### Controls
- Mouse click: Add waypoints (green dots/lines).
- Enter: Start simulation.
- Space: Pause/resume.
- Esc: Quit.

## How it works
1. Simulator generates noisy robot motion and landmark observations.
2. RobotSlam updates its belief on the robot's trajectory and landmark positions.
3. True positions and estimates are drawn together for comparison.

## Demo
1. Draw a path by clicking points on the screen.
2. Press Enter to start the robot following that path.
3. Adjust noise sliders to see how uncertainty affects SLAM performance.
