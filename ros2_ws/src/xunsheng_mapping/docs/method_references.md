# Online acoustic-range mapping method notes

This stage is simulation-only. The robot's online mapping and exploration
processes receive wheel odometry, an active echo-range scan, and the map created
by SLAM. The existing apartment map is reserved for offline scoring.

## GitHub implementations reviewed on 2026-12-25

| Project | Relevant method | Fit and limitation |
|---|---|---|
| [pffelix/Inertial-Acoustic-SLAM](https://github.com/pffelix/Inertial-Acoustic-SLAM) | Active sine sweeps, impulse-response processing, inertial fusion, and indoor boundary mapping | Closest indoor precedent. It uses an audio/IMU stack and a Windows/JUCE-oriented implementation. The current simulation does not synthesize microphone waveforms or impulse responses, so its estimator cannot be directly reused. |
| [halajun/acoustic_slam](https://github.com/halajun/acoustic_slam) | Dense subframe side-scan-sonar mapping, dead-reckoning correction, GTSAM optimization | Demonstrates sonar scan matching and factor-graph mapping. It targets underwater bathymetry and is GPL-3.0, so this project uses it as a method reference and does not copy its code. |
| [jake3991/sonar-SLAM](https://github.com/jake3991/sonar-SLAM) | Imaging-sonar scan matching, ICP point clouds, and iSAM2 pose-graph SLAM | Useful for front-end scan matching and loop-closure design. It targets underwater 3-DOF sonar and ROS 1, unlike this indoor 2-D ROS 2 simulation. |
| [SteveMacenski/slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | 2-D scan matching, asynchronous online mapping, pose-graph optimization, and loop closure | Chosen as the maintained ROS 2 mapping backend. It is sensor-agnostic over `LaserScan`, so this project supplies a separate simulated active-echo scan. |

## Method adopted here

The current Gazebo stage models an active pulse-echo sensor as 720 geometric
range rays with 12 m maximum range and range noise. The first collision return
is used as the echo range. This enables a reproducible map-building experiment
without exposing the reference map to the robot. It is a sensor-level
range-abstraction and does not model sound pressure, room impulse responses,
frequency-dependent absorption, reverberation, or multi-path ambiguity.

`slam_toolbox` receives this scan and wheel-encoder odometry. Its scan matching
and pose-graph loop closure provide a stronger full-map baseline than a new
uncorrected occupancy-grid integrator. Nav2 consumes only the map published by
SLAM and the same echo scan. A frontier explorer selects goals from unknown
regions adjacent to known free space. The reference map and known spawn pose
are reserved for offline map comparison.

This architecture isolates the first question, which is whether the robot can
explore and reconstruct the apartment from simulated echoes. Later, a separate
stage can replace the geometric echo abstraction with waveform-level chirp and
impulse-response simulation while keeping the map and scan interfaces stable.
