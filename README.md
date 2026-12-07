# F1TENTH Autonomous Racing — Follow-the-Gap

**Platform:** F1TENTH Gym Simulator  
**Framework:** ROS 2 Humble  
**Language:** Python  
**Main method:** Follow-the-Gap with Disparity Extender

This repository contains the controller implementation and the documentation/evidence for two F1TENTH driving challenges.

## Project overview

The reactive controller uses LiDAR scans to identify a safe open driving gap, extend obstacle boundaries by the vehicle footprint, calculate steering, and apply speed limits based on curvature and obstacle distance. Odometry is used for vehicle-state and lap tracking.

## Challenges

| Challenge | Scenario | Objective | Evidence status |
|---|---|---|---|
| [Challenge 1 — Static Obstacles](challenge_1_static_obstacle/README.md) | Track with static obstacles | Complete 10 laps without collision | Evidence to be added |
| [Challenge 2 — Dynamic Obstacles](challenge_2_dynamic_obstacle/README.md) | Ego vehicle with 3 moving opponent vehicles | Complete the required laps while avoiding moving vehicles | Evidence to be added |

For Challenge 2, the planned setup uses three opponent vehicles with approximately 5 m spacing, with the Ego vehicle starting behind them. Final lap and collision results must be confirmed from simulator runs and supporting evidence before being reported as completed.

## Repository structure

```text
F1TENTH-Follow-The-Gap-Controller/
├── README.md
├── fast_gap_catalunya.py
├── maps/
├── challenge_1_static_obstacle/
│   ├── README.md
│   ├── controller/
│   ├── results/
│   ├── screenshots/
│   ├── videos/
│   └── rosbags/
├── challenge_2_dynamic_obstacle/
│   ├── README.md
│   ├── controller/
│   ├── results/
│   ├── screenshots/
│   ├── videos/
│   └── rosbags/
└── docs/
```

## Main controller

The existing `fast_gap_catalunya.py` file is the original Catalunya Follow-the-Gap controller currently tracked at the repository root. Challenge-specific controller versions and run configurations should be stored in their respective challenge folders so that the two experiments remain reproducible and separate.

### Algorithm outline

1. Preprocess LiDAR ranges and handle invalid measurements.
2. Select the forward field of view.
3. Detect adjacent-beam disparities.
4. Extend obstacle boundaries using the vehicle half-width and safety margin.
5. Identify a continuous safe gap.
6. Select a target direction and calculate steering.
7. Limit speed using curvature, braking distance, and front-obstacle distance.
8. Use odometry to track vehicle movement and lap completion.

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- F1TENTH Gym Simulator and ROS bridge
- Python 3
- NumPy
- ROS 2 packages: `rclpy`, `sensor_msgs`, `nav_msgs`, and `ackermann_msgs`

## Setup

Clone the repository:

```bash
git clone https://github.com/PhamHuynhMinhTriet/F1TENTH-Follow-The-Gap-Controller.git
cd F1TENTH-Follow-The-Gap-Controller
```

Source ROS 2 and the simulator workspace in the terminal used to run the controller:

```bash
source /opt/ros/humble/setup.bash
source ~/sim_ws/install/setup.bash
```

The simulator workspace path and map configuration must match the local installation. See the relevant challenge README before running an experiment.

## Results and evidence policy

Only report measured lap times, collision counts, completion status, and speed statistics when they are supported by the corresponding simulator output, CSV/log files, screenshots, videos, or rosbags.

- Do not treat a planned run as a completed run.
- Do not use placeholder values as measured results.
- Keep Challenge 1 and Challenge 2 evidence in separate folders.
- Large rosbags may need to be shared through Git LFS or an external storage link rather than committed directly to normal Git history.

At the moment, the challenge folders are prepared for the controller versions and evidence to be added. Results will be updated after the corresponding files and run records are checked.

## Existing demonstration

The repository's earlier Catalunya demonstration is available here: [F1TENTH Catalunya Demonstration](https://www.youtube.com/watch?v=6euCGZO7tko). It is retained as a legacy project demonstration and is not, by itself, evidence that either new challenge has been completed.
