# PX4 Vision workspace

## Roadmap

### Phase 1 — Workspace foundations

- [x] Create personal repositories and pin Git submodules.
- [x] Set up PX4 v1.18.0, ROS 2 Jazzy and Gazebo Harmonic.
- [x] Build PX4 SITL and Pixhawk 6C firmware.
- [x] Implement `vicon_simulator`.
- [x] Verify the Vicon → ROS 2 → XRCE-DDS → EKF2 path.
- [x] Verify static localization without GNSS.

### Phase 2 — Simulation and hardware validation

#### 2.1 Simulation environment

- [x] Reproduce GNSS-denied Gazebo sessions without changing the upstream model.
- [x] Set `vicon_pose` as the default and retain `vicon_xy` for optional comparisons.
- [x] Move shared and profile-specific PX4 settings into `px4/params/sitl/*.params`.
- [x] Automate launch and shutdown.
- [x] Verify headless mode, Gazebo GUI and QGroundControl connectivity.

#### 2.2 Closed-loop SITL

- [x] Verify preflight checks, arming, takeoff and hover.
- [x] Test horizontal position, height and yaw steps.
- [x] Track a circle and a figure eight.
- [x] Verify landing and automatic disarm.

#### 2.3 Analysis and software release

- [x] Automate ULog analysis and plotting.
- [x] Compare Gazebo truth, Vicon measurements and EKF2 estimates.
- [x] Record position, velocity, attitude and tracking errors for the stock controller.
- [x] Repeat the complete default flight after extracting the parameter files.
- [x] Commit and push the Phase 2 software changes.

#### 2.4 Pixhawk 6C Mini SIH

Keep the bench board separate from both aircraft. Back up parameters and verify
actuator isolation before changes. The initial SIH setup used PX4 v1.14.3.

- [x] Back up the original board parameters.
- [x] Configure SIH Quadrotor X and verify simulated sensors and outputs.
- [x] Measure disarmed CPU, RAM and work queue rates over USB.
- [x] Align Mini firmware with PX4 v1.18.0 and repeat the hardware baseline.
- [x] Maintain separate SIH settings under `px4/params/sih/`.
- [x] Verify closed-loop flight on the SIH board.

#### 2.5 Hardware communications

- [ ] Obtain a compatible TELEM2 USB-UART adapter.
- [ ] Check firmware/message compatibility and verify serial XRCE-DDS.
- [ ] Measure latency, jitter, throughput and processor load.
- [x] Evaluate simulated Vicon input to SIH over USB. Verified the pose path only, with EV fusion off. See README for timing limits.

### Phase 3 — Vicon realism and robustness

- [ ] Configure position and attitude measurement noise.
- [ ] Model latency and timing jitter.
- [ ] Model rigid-body frame offsets.
- [ ] Simulate random drops and sustained occlusions.
- [ ] Test in-flight tracking loss and recovery.
- [ ] Identify measurement characteristics from Vicon Tracker 3.10 recordings.

### Phase 4 — Custom PX4 control

- [ ] Trace the stock controller architecture and uORB data flow.
- [ ] Investigate dynamic trajectory tracking error.
- [ ] Quantify velocity and acceleration feedforward effects.
- [ ] Verify out-of-tree module builds.
- [ ] Create a PX4 Vision board configuration and check flash usage.
- [ ] Implement custom control modules.
- [ ] Evaluate EKF2 feedback and direct Vicon pose feedback.
- [ ] Run SITL and SIH regressions for each controller.
- [ ] Compare results with the stock controller baseline.

### Phase 5 — Recover Vision 01

#### 5.1 Hardware inventory and onboard software

- [ ] Inventory hardware and back up the complete original system.
- [ ] Upgrade UP Core to Ubuntu 24.04.
- [ ] Install ROS 2 Jazzy and the XRCE-DDS Agent.
- [ ] Assess Structure Core camera compatibility.
- [ ] Upgrade Pixhawk 6C firmware.

#### 5.2 Whole-aircraft SIH on Vision 01

- [ ] Back up flight parameters and maintain a separate Vision 01 SIH profile.
- [ ] Remove propellers, physically isolate ESCs and actuators, and verify simulated outputs on the onboard Pixhawk 6C.
- [ ] Verify UP Core startup, ROS 2, XRCE-DDS and the installed UART link after a cold boot.
- [ ] Feed timestamped SIH ground truth through the simulated Vicon source and onboard pose bridge. Verify EKF2 fusion without GNSS.
- [ ] Exercise simulated takeoff, hover, trajectory tracking, landing and disarm. Record timing, resource use and recovery after a link interruption.

#### 5.3 Restore flight configuration and accept Vision 01

- [ ] Stop simulated inputs, restore the aircraft flight profile, reboot and verify SIH is disabled before reconnecting actuators.
- [ ] Calibrate sensors and Vicon rigid-body frames.
- [ ] Verify real Vicon fusion.
- [ ] Complete bench checks and flight acceptance.

### Phase 6 — High-fidelity PX4 Vision v1.5 model

- [ ] Measure mass, center of mass and inertia.
- [ ] Identify motor thrust, reaction torque and dynamics.
- [ ] Maintain a separate Gazebo SDF model alongside upstream `gz_px4vision`.
- [ ] Measure sensor positions and orientations.
- [ ] Identify aerodynamic parameters.
- [ ] Validate the model against flight logs and Vicon trajectories.
- [ ] Compare simulation and real flight performance.

### Phase 7 — Optional external HITL

- [ ] Assess Gazebo Harmonic HITL interfaces.
- [ ] Send simulated sensor measurements over MAVLink HIL.
- [ ] Feed hardware actuator outputs back into Gazebo.
- [ ] Integrate the UART Vicon link.
- [ ] Verify the complete hardware-in-the-loop system.

## Priorities and dependencies

| Priority | Work | Hardware |
| --- | --- | --- |
| P0 | Parameter regression, commit and push (complete) | None |
| P1 | Mini firmware alignment, SIH profiles and closed-loop SIH (complete) | Mini |
| P1 | Stock PX4 control architecture | None |
| P2 | Vicon simulation improvements and custom controllers | None for SITL |
| P3 | UART and DDS measurements | Mini and USB-UART adapter |
| P3 | Aircraft recovery, whole-aircraft SIH and model identification | PX4 Vision |
| P4 | External HITL | As needed |

Phases 3 and 4 can proceed independently while hardware is unavailable.
