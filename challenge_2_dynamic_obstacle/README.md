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

The final simulator configuration and exact starting positions should be recorded with the run evidence.

## ROS 2 topics

The simulator session exposed these odometry topics:

| Vehicle | Odometry topic |
|---|---|
| Ego | `/ego_racecar/odom` |
| Opponent 1 | `/opp_racecar/odom` |
| Opponent 2 | `/opp2_racecar/odom` |
| Opponent 3 | `/opp3_racecar/odom` |

The controller publishes driving commands only for the Ego vehicle. Opponent odometry is subscribed to for monitoring and lap statistics; it is not used to send drive commands to the opponents.

## Controller and telemetry

The four-car lap timer was run with a target of 10 laps. The terminal output recorded separate lap timing for each vehicle.

### Recorded results

| Metric | Ego | Opponent 1 | Opponent 2 | Opponent 3 |
|---|---:|---:|---:|---:|
| Completed laps | 10/10 | 10/10 | 10/10 | 10/10 |
| Average lap time (s) | 68.089 | 84.121 | 84.124 | 84.125 |
| Best lap time (s) | 67.380 | — | — | — |
| Best lap number | 9 | — | — | — |
| Top speed shown (m/s) | 6.00 | 5.00 | 5.00 | 5.00 |
| Minimum speed shown (m/s) | 1.10 | 5.00 | 5.00 | 5.00 |

**Ego lap-time record (seconds):**

| Lap | Time | Lap | Time |
|---:|---:|---:|---:|
| 1 | 68.099 | 6 | 68.099 |
| 2 | 67.950 | 7 | 68.831 |
| 3 | 67.599 | 8 | 67.958 |
| 4 | 67.410 | 9 | **67.380** |
| 5 | 67.831 | 10 | 69.730 |

The speed values above are copied from the terminal telemetry display. The minimum Ego speed of 1.10 m/s is the lowest value shown across its recorded laps. Opponent speed values were displayed as 5.00 m/s throughout the run.

### Run status

- All four vehicles reached **10/10 laps**.
- Ego best lap: **67.380 s (Lap 9)**.
- Ego average lap: **68.089 s**.
- Opponent average lap times were approximately **84.12 s**.

**Collision status is not established by the lap-timer screenshots.** Confirm collision counts from the simulator/video before reporting a collision-free result.

## Evidence

- **Run video:** [Watch the Challenge 2 video](https://youtu.be/YPHi864jd_c)
- **Evidence folder:** [Open the Google Drive folder](https://drive.google.com/drive/folders/16x1dm8bYM-IT3xf_W5HoMsvuB2cmCxTc?hl=vi)
- `screenshots/`: terminal screenshots showing the four-car lap timer and final summary.
- `results/`: saved per-vehicle lap-time and speed summary.
- `videos/`: dynamic-obstacle run recording.
- `rosbags/`: ROS 2 bag containing `/scan`, Ego odometry, all three opponent odometry topics, and relevant drive-command topic(s).

The Google Drive folder is the external evidence location supplied for this challenge. The video link is the supplied run recording.

## Run instructions

The four-car lap timer monitors the Ego and three opponent odometry topics. It sends driving commands only to Ego; the opponent vehicles must be running in the simulator independently.

Record the exact simulator launch command, opponent configuration, controller parameters, and rosbag topic list alongside the final run evidence.

## Completion checklist

- [x] Three opponent odometry streams monitored.
- [x] Independent lap tracking verified for all four vehicles.
- [x] All four vehicles completed 10 laps.
- [x] Per-vehicle lap-time averages recorded.
- [ ] Ego controller source and final parameters added.
- [ ] Opponent spacing and Ego starting position verified in evidence.
- [ ] Collision result verified from video/simulator.
- [ ] Terminal screenshots committed to `screenshots/`.
- [ ] ROS bag uploaded and checked.
