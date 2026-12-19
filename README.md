# PX4 Vision v1.5 workspace

Develop flight software in PX4. ROS 2 only supplies external pose measurements.
The initial target is Vision 01. No hardware calibration or flight parameters are included.

## Checkout

After the first push, clone with submodules.

```bash
git clone --recursive git@github.com:zichen929/px4vision_ws.git
cd px4vision_ws
git submodule status --recursive
```

For an existing checkout with clean submodules, use
`git submodule update --init --recursive`. Avoid `--remote` when reproducing a run.
A leading minus indicates an uninitialized dependency, a plus a different commit.

| Path | Baseline | Role |
| --- | --- | --- |
| px4/PX4-Autopilot | zichen929, v1.18.0 | Firmware and simulation |
| ros2_ws/src/px4_msgs | PX4, v1.18.0 | DDS messages |
| ros2_ws/src/px4_ros_com | PX4, 86e9aeb20e | Frame transforms |
| ros2_ws/src/vicon_bridge/vicon_receiver | zichen929, 49a026301e | Vicon DataStream client |

Gitlinks pin full commits. Create a local branch before editing a detached submodule.
Publish any new submodule commits to your fork before publishing a parent commit that references them.
Keep PX4 and px4_msgs definitions aligned when upgrading.
Reserve px4/external for out-of-tree modules and px4/QGC/vision01 and vision02 for
separate parameter snapshots. Review snapshots for sensitive data before committing.

## Build from the repository root

Use Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html),
colcon and the [PX4 development tools](https://docs.px4.io/main/en/dev_setup/dev_env_linux_ubuntu).
See px4/PX4-Autopilot/Tools/setup/ubuntu.sh for the pinned tool setup.
Start a clean shell without other ROS workspaces.

```bash
source /opt/ros/jazzy/setup.bash
make -C px4/PX4-Autopilot -j8 px4_sitl_default
make -C px4/PX4-Autopilot -j8 px4_fmu-v6c_default
(cd ros2_ws && CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --symlink-install --parallel-workers 2)
source ros2_ws/install/setup.bash
ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 scripts/check_bridge.py
```

The firmware target assumes Pixhawk 6C. Verify the installed board before flashing.
The test uses synthetic PoseStamped input and isolated topics. It starts only the bridge.

## Vicon

The bridge is adapted from ANCL/fy690s_ws at adf532ce43, without offboard_control.
Inspect launch arguments without connecting to a server.

```bash
ros2 launch vicon_px4_bridge vicon_bridge.py --show-args
```

For a bench setup, supply the actual server and full receiver topic.

```bash
ros2 launch vicon_px4_bridge vicon_bridge.py hostname:="<server>" vicon_topic:="/vicon/<subject>/<segment>"
```

The default receiver namespace is vicon. The TF frame name is independent of subject and segment.
Verify the receiver's mapped world is ENU and the rigid body is FLU. The bridge converts
to NED/FRD and publishes pose only on /fmu/in/vehicle_visual_odometry.
The receiver uses host time. Check clock synchronization, latency and EKF2 fusion on the bench.
A matching Micro XRCE-DDS Agent and PX4 client are required for the PX4 link.

## Initial local verification

On Ubuntu 24.04.5, Jazzy and ARM GCC 13.2.1 both targets built. The default
FMU-v6C image used 1,920,456 of 1,966,080 bytes of application flash.
All four ROS packages built. The receiver emitted an unused frame_number warning.

The simulation check used PX4 SIH (sihsim_quadx), Micro XRCE-DDS Agent 2.4.3,
ROS domain 91, PX4 namespace visiontest and UDP port 18941. In a fresh SITL
instance only, EKF2_EV_CTRL was set to 1. A stationary zero-position ENU pose
with identity orientation was sent at approximately 50 Hz through the bridge.
Five consecutive estimator_status_flags samples reported cs_ev_pos. The PX4
listener for estimator_aid_src_ev_pos reported fused=True and innovation_rejected=False.
This checks horizontal position fusion with simulated sensors. It does not
validate real tracking, vertical or yaw fusion, flight dynamics or airworthiness.

## Gazebo Vicon simulation

Build the ROS workspace as above, including vicon_simulator (Jazzy gz_transport_vendor
and gz_msgs_vendor, Gazebo Harmonic). Use three terminals from the workspace root.
In each, source the workspace and select the same simulation-only domain and partition.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1 GZ_PARTITION=visionlink18
```

1. Start the agent with `MicroXRCEAgent udp4 -p 18941`.
2. Run `ros2 launch vicon_simulator vicon_simulator.launch.py`.
3. Launch the official model in a fresh, temporary SITL root to isolate simulation parameters.

```bash
b="$PWD/px4/PX4-Autopilot/build/px4_sitl_default"
(
  set -e
  cd "$(mktemp -d)"
  cp "$b/rootfs/gz_env.sh" .
  HEADLESS=1 PX4_SIM_MODEL=gz_px4vision PX4_UXRCE_DDS_PORT=18941 \
    PX4_PARAM_EKF2_EV_CTRL=1 PX4_PARAM_UXRCE_DDS_SYNCT=0 "$b/bin/px4" "$b/etc"
)
```

The simulator selects model `px4vision_0` from `/world/default/pose/info`.
It publishes map-frame ENU/FLU poses on `/vicon/vision01/vision01` at 50 Hz of
simulation time, limited by Gazebo updates. Override world, model, rate_hz,
vicon_topic or ev_topic as launch arguments. The existing vicon_to_px4_ev node
converts to NED/FRD and publishes on `/fmu/in/vehicle_visual_odometry`.
Run only one pose source and bridge per vehicle. The ideal source bypasses the
DataStream SDK and does not model noise, latency or marker offsets.

Gazebo stamps and PX4 SITL share simulation time. Disable XRCE host clock correction
only for this simulation. Keep hardware time synchronization separate.
This test enables horizontal external position fusion alongside default sensors.
In the PX4 shell, check `listener vehicle_visual_odometry` for recent samples and
`listener estimator_aid_src_ev_pos` for advancing time_last_fuse, fused=True and
innovation_rejected=False. No arming or GCS is required. Use `shutdown` in PX4
and Ctrl+C in the other terminals. If the headless server remains running, stop it
from the same Gazebo partition with the following command.

```bash
gz service -s /server_control --reqtype gz.msgs.ServerControl --reptype gz.msgs.Boolean --timeout 2000 --req "stop: true"
```

## GNSS-denied SITL

After building PX4 SITL and the ROS packages, open a fresh Bash terminal and run:

```bash
cd ~/Workspace/px4vision_ws
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
```

The launcher starts Gazebo, PX4 SITL, Micro XRCE-DDS Agent, the Vicon simulator
and the pose bridge together. Skip the manual three-terminal procedure above.
Run one session at a time. The launcher
uses ROS domain 93, localhost discovery, XRCE UDP 18943 and PX4 instance 0.
The simulator runs a temporary copy of px4vision without NavSat. Both profiles
disable GNSS and optical flow fusion and use Gazebo sample time without XRCE
clock correction. Keep these settings separate from real aircraft.

| Profile | External pose fusion | Other references |
| --- | --- | --- |
| `vicon_pose` (default) | XYZ and yaw | Vision height reference, no barometer, magnetometer or range fusion |
| `vicon_xy` (optional comparison) | Horizontal position | Barometer and magnetometer |

Edit [common.params](px4/params/sitl/common.params) for shared settings and
[vicon_pose.params](px4/params/sitl/vicon_pose.params) or
[vicon_xy.params](px4/params/sitl/vicon_xy.params) for profile overrides.
Use one `PARAM_NAME numeric_value` pair per line. Comments start with `#`.
The launcher reads common settings first, then the selected profile. The last
value for each name wins. It passes these settings to PX4 via `PX4_PARAM_*`
at startup. Restart SITL to apply edits. These files use a two-column format
specific to the launcher. Keep QGC exports in `px4/QGC/`. SITL does not load
`px4/params/sih/` or `px4/params/controllers/`.

Run one of the following commands. Interactive sessions stop with Ctrl+C.
For QGroundControl, use its local UDP link on port 14550 with the simulator alone.

```bash
# Interactive Gazebo GUI with Vicon XYZ and yaw
python3 scripts/sitl/run.py --gui

# Headless simulation without an automatic flight
python3 scripts/sitl/run.py

# Automated headless flight with Vicon XYZ and yaw
python3 scripts/sitl/run.py --flight
```

For an optional horizontal-only comparison, run
`python3 scripts/sitl/run.py --profile vicon_xy --flight`.

### Shared Offboard experiment

`--flight` launches [flight.py](scripts/offboard/flight.py) with `--frame local --execute`
and writes the reference in the SITL run directory. The runner still owns simulator
startup and shutdown. Keep UDP 14540/14580 isolated from hardware.
For a separate client, start SITL without `--flight`, then use another terminal:

```bash
# Check the heartbeat and local position without issuing flight commands
python3 scripts/offboard/flight.py --connection udpin:127.0.0.1:14540

# Run on the local simulator. Use its printed run directory for analysis.
python3 scripts/offboard/flight.py --connection udpin:127.0.0.1:14540 --frame local --execute --run /tmp/vision-vicon_pose-REPLACE_WITH_RUN_ID
```

The same client accepts a serial device with pyserial installed. These examples
only check telemetry. Verify the actual device, baud rate and system ID first.

```bash
python3 scripts/offboard/flight.py --connection /dev/ttyACM0
python3 scripts/offboard/flight.py --connection /dev/ttyUSB0 --baud 921600 --system 1
```

Use a dedicated MAVLink link carrying HEARTBEAT and LOCAL_POSITION_NED, separate
from XRCE-DDS. The first PX4 autopilot heartbeat selects the system unless
`--system` is specified. Use only one vehicle per link. The default SITL endpoint
accepts packets from localhost port 14580 only.

**`--execute` switches to Offboard, arms and flies automatically.** The client
sends a GCS heartbeat, checks command acknowledgements and streams local NED
position and yaw at a nominal 50 Hz without velocity or acceleration feedforward.
The sequence is takeoff, hover, north and height steps, yaw step, circle, figure
eight, hold and land. It waits for automatic disarm. Stopping the script does
not command a landing. Hardware flight acceptance is pending.

The standalone default `--frame relative` translates XYZ by the first local
position. Yaw stays absolute. `--frame local` uses the PX4 local NED origin,
which must be aligned with the lab frame for fixed lab targets.
Without `--run`, the client creates a temporary output directory. An existing
`reference.csv` is never overwritten. The CSV records estimated PX4 boot time
(`seconds`) and the host monotonic send time (`sent_monotonic`, seconds).

### SITL analysis

After the automated flight finishes, replace the example path below with the
directory printed after `Run directory:` at startup. Pass the whole directory
containing `reference.csv` and `log/` to the analyzer.

```bash
python3 scripts/sitl/analyze.py /tmp/vision-vicon_pose-REPLACE_WITH_RUN_ID
```

Analysis uses pyulog, NumPy, SciPy and Matplotlib. It checks the fusion and
arm/landing sequence, prints phase-wise RMSE and saves tracking.png. The tracking
error compares sent positions with Gazebo truth at command times, including lag.
Attitude error is the angle of the relative rotation. Preserve the run directory
outside /tmp to retain results.

### Phase 2 baseline (2026-12-18)

PX4 v1.18.0 stock controller, Gazebo Harmonic, profile `vicon_pose`, ideal Vicon at 50 Hz.
The simulated vehicle took off, tracked the commands, landed and disarmed.
No GNSS, optical flow or auxiliary global position fusion was observed.
The table reports a single run, including command transients, with no lag compensation.

| Segment | EKF position RMSE (m) | EKF velocity RMSE (m/s) | Attitude RMSE (deg) | Tracking RMSE (m) |
| --- | ---: | ---: | ---: | ---: |
| Hover (6 s after takeoff segment) | 0.00993 | 0.01754 | 0.16245 | 0.05531 |
| Circle (1 m radius, 16 s) | 0.01299 | 0.02220 | 0.20532 | 0.66356 |
| Figure eight (20 s) | 0.01531 | 0.02678 | 0.17106 | 0.57158 |

The curved trajectories show substantial tracking error despite small estimation
errors. This baseline does not establish real flight performance.

### Pixhawk 6C Mini bench

The dedicated Mini runs the workspace PX4 v1.18.0 FMUv6C build (935addf1d6).
It is configured for onboard SIH Quadrotor X, with simulated GNSS. Keep ESCs and
actuators disconnected. Back up the board before any changes. Never apply bench
settings to the aircraft. Both parameter backups and raw measurements stay outside Git.

[mini_quad.params](px4/params/sih/mini_quad.params) records the 12 selected settings
for this bench. It is a two-column comparison profile, not a full QGC restore file.
To check a five-column QGC export offline without touching USB, run

```bash
python3 scripts/sih/check_params.py /path/to/mini-export.params
```

For a new bench setup, select SIH Quadrotor X (1100), reboot and confirm
SYS_HITL=2, simulator_sih running, pwm_out_sim using HIL_ACT, valid local position
and a passing preflight check. The v1.18.0 upgrade preserved the selected airframe.
The USB flight check used the PX4 console's takeoff and land commands, with an
intervening position hold and normal automatic disarm. Only the onboard model
was used. No Gazebo, Vicon aiding or TELEM2 link participated in this flight.

| Disarmed SIH measurement | v1.14.3 | v1.18.0 |
| --- | ---: | ---: |
| CPU, 10 cpuload samples | 19.19% | 25.11% |
| RAM, 10 cpuload samples | 25.10% | 26.94% |
| Rate control | 800 Hz | 800 Hz |
| Attitude control | 200 Hz | 200 Hz |
| Position control | 99.4 Hz | 100 Hz |
| EKF2 | 200 Hz | 200 Hz |

The rates are work queue snapshots. XRCE-DDS was stopped. These short samples
do not establish worst-case latency. On the v1.18.0 flight the takeoff target was
2.5 m. From seconds 17–23 of the recording, 150 samples averaged 2.548 m above
initial ground truth and 2.490 m for EKF local height (-z). Telemetry ended with
a landed, disarmed heartbeat confirmed separately from the pose samples.

#### Simulated Vicon feasibility

A separate disarmed USB check requested HIL_STATE_QUATERNION at 25 Hz.
The host converted SIH latitude, longitude and altitude to local NED relative
to the first sample, retained the FRD attitude and returned pose-only MAVLink
ODOMETRY (VISION). PX4 published vehicle_visual_odometry. EKF2_EV_CTRL remained
zero. This checks the input route only. The stream has quantized geographic
coordinates and time_usec was zero. For accurate timing, export the original
timestamped local position and attitude ground truth before evaluating fusion.
Do not use EKF estimates as simulated measurements. TELEM2 and serial DDS are pending.
