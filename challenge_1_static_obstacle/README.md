# Challenge 1 — Static Obstacle Avoidance

## Objective

Drive the F1TENTH Ego vehicle around the track containing static obstacles and complete **10 consecutive laps without collision**.

## Scenario

- Environment: F1TENTH Gym Simulator.
- Obstacle type: static obstacles placed on the track.
- Controller: Follow-the-Gap with Disparity Extender.
- Lap tracking: odometry-based lap timer.

## Controller

The challenge-specific controller and run configuration belong in `controller/`.

| File | Purpose | Status |
|---|---|---|
| Controller source | Static-obstacle driving controller | PENDING |
| Run configuration | Parameters used for the recorded run | PENDING |

## Results

| Metric | Result |
|---|---:|
| Target laps | 10 |
| Completed laps | PENDING |
| Collisions | PENDING |
| Best lap time | PENDING |
| Average lap time | PENDING |

The result fields remain pending until the matching run log or evidence is added.

## Evidence

- `results/`: lap-time table, CSV, and run summary.
- `screenshots/`: simulator and terminal screenshots.
- `videos/`: complete or representative run recording.
- `rosbags/`: ROS 2 bag containing the topics needed to reproduce or inspect the run.

## Run instructions

Add the exact simulator launch command, controller command, and ROS parameters used for the verified run here.

## Completion checklist

- [ ] Controller source added.
- [ ] Exact run configuration documented.
- [ ] 10 laps completed.
- [ ] Zero collisions verified.
- [ ] Lap-time results saved.
- [ ] Screenshots/video added.
- [ ] ROS bag added or external archive linked.
