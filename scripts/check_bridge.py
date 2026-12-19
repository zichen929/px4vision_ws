"""Exercise the installed bridge on private topics without a Vicon server or PX4."""
import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleOdometry
from rclpy.qos import qos_profile_sensor_data


def main():
    rclpy.init()
    node = rclpy.create_node('check_bridge')
    pub = node.create_publisher(PoseStamped, '/check/pose', 10)
    received = []
    node.create_subscription(VehicleOdometry, '/check/odom', received.append,
                             qos_profile_sensor_data)
    pose = PoseStamped()
    pose.header.stamp.sec = 12
    pose.header.stamp.nanosec = 345000
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = 1., 2., 3.
    pose.pose.orientation.w = 1.
    proc = subprocess.Popen([
        'ros2', 'run', 'vicon_px4_bridge', 'vicon_to_px4_ev', '--ros-args',
        '-p', 'vicon_topic:=/check/pose', '-p', 'ev_topic:=/check/odom'],
        start_new_session=True)
    try:
        deadline = time.monotonic() + 15
        while not received and time.monotonic() < deadline and proc.poll() is None:
            pub.publish(pose)
            rclpy.spin_once(node, timeout_sec=0.1)
        if not received:
            raise RuntimeError('No odometry received')
        odom = received[0]
        assert odom.pose_frame == VehicleOdometry.POSE_FRAME_NED
        assert list(odom.position) == [2., 1., -3.]
        assert math.isclose(abs(odom.q[0] + odom.q[3]), math.sqrt(2), abs_tol=1e-5)
        assert abs(odom.q[1]) + abs(odom.q[2]) < 1e-5
        assert odom.timestamp_sample == 12000345
        assert all(math.isnan(v) for v in odom.velocity)
        print('PASS: NED pose, FRD orientation, sample time and unknown velocity')
    finally:
        if proc.poll() is None:
            import os
            import signal
            os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
