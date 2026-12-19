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
