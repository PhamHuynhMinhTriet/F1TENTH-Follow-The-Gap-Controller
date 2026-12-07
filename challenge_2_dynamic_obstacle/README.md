# Challenge 2 — Dynamic Obstacle Avoidance

## Objective

Run the Ego vehicle in an environment with **three moving opponent vehicles** and avoid collisions while completing the required laps.

## Scenario setup

- Ego vehicle: follows the selected racing line using the reactive controller.
- Opponents: three moving vehicles acting as dynamic obstacles.
- Planned opponent spacing: approximately **5 m** between vehicles.
- Ego starting position: behind the opponent group.
- Sensor input: Ego LiDAR scan.
- Lap and speed measurements: odometry topics for the vehicles.

The final simulator configuration and exact starting positions must be recorded with the run evidence.

## ROS 2 topics

The current simulator session exposed these odometry topics:

| Vehicle | Odometry topic |
|---|---|
| Ego | `/ego_racecar/odom` |
| Opponent 1 | `/opp_racecar/odom` |
| Opponent 2 | `/opp2_racecar/odom` |
| Opponent 3 | `/opp3_racecar/odom` |

The controller should publish driving commands only for the Ego vehicle. Opponent odometry is subscribed to for monitoring and lap statistics; it must not be used to send drive commands to the opponents.

## Controller and telemetry

The challenge-specific controller, parameters, and lap-timing implementation belong in `controller/`.

| Measurement | Ego | Opponent 1 | Opponent 2 | Opponent 3 |
|---|---|---|---|---|
| Lap times | PENDING | PENDING | PENDING | PENDING |
| Top speed | PENDING | PENDING | PENDING | PENDING |
| Minimum speed | PENDING | PENDING | PENDING | PENDING |
| Completed laps | PENDING | PENDING | PENDING | PENDING |

## Results

| Metric | Result |
|---|---:|
| Target laps | 10 (confirm against final rubric) |
| Ego collisions | PENDING |
| Opponent collisions | PENDING |
| Ego best lap | PENDING |
| Run completion | PENDING |

Do not replace pending values until the simulator run and its evidence have been checked.

## Evidence

- `results/`: per-vehicle lap-time and speed summary.
- `screenshots/`: simulator layout and terminal telemetry.
- `videos/`: dynamic-obstacle run recording.
- `rosbags/`: `/scan`, Ego odometry, all three opponent odometry topics, and relevant drive-command topic(s).

## Run instructions

Document the exact simulator launch, opponent configuration, controller command, and ROS parameters after the final configuration is confirmed.

## Completion checklist

- [ ] Three moving opponents configured.
- [ ] Opponent spacing and Ego starting position documented.
- [ ] Ego controller source and parameters added.
- [ ] Independent lap tracking verified for all four vehicles.
- [ ] Required laps completed.
- [ ] Collision result verified.
- [ ] Per-vehicle lap/speed statistics saved.
- [ ] Video and screenshots added.
- [ ] ROS bag recorded and checked.
