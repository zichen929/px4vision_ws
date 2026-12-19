"""Local SITL test. Commander commands go only to the child process stdin."""
import csv
from math import cos, pi, sin
import time

from pymavlink import mavutil


def target(t):
    if t < 8:
        return 'takeoff', 0, 0, -1.5, pi/2
    t -= 6
    if t < 8:
        return 'hover', 0, 0, -1.5, pi/2
    if t < 13:
        return 'step', 1, 0, -1.5, pi/2
    if t < 18:
        return 'height', 1, 0, -2, pi/2
    if t < 23:
        return 'yaw', 1, 0, -2, 0
    if t < 39:
        a = 2*pi*(t-23)/16
        return 'circle', cos(a), sin(a), -2, 0
    if t < 59:
        a = 2*pi*(t-39)/20
        return 'eight', cos(a), 0.5*sin(2*a), -2, 0
    return 'hold', 1, 0, -2, 0


def fly(px, run):
    def command(text):
        print(text, flush=True)
        px.stdin.write((text+'\n').encode())
        px.stdin.flush()

    link = mavutil.mavlink_connection('udpin:127.0.0.1:14540', source_system=245)
    link.port.connect(('127.0.0.1', 14580))
    gcs = mavutil.mavlink_connection("udpout:127.0.0.1:18570", source_system=255)
    heartbeat = 0
    deadline = time.monotonic() + 300
    start = None
    mode = 'wait'
    armed = False
    with (run / 'reference.csv').open('w') as file:
        writer = csv.writer(file)
        writer.writerow(['seconds', 'phase', 'x', 'y', 'z', 'yaw'])
        while time.monotonic() < deadline and px.poll() is None:
            if time.monotonic() >= heartbeat:
                gcs.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, 8, 0, 0, 4)
                heartbeat = time.monotonic() + 1
            msg = link.recv_match(type=['LOCAL_POSITION_NED', 'HEARTBEAT'], blocking=True, timeout=1)
            if not msg or msg.get_srcComponent() != 1:
                continue
            if msg.get_type() == 'HEARTBEAT':
                armed = bool(msg.base_mode & 128)
                if mode == 'land' and not armed:
                    print('Disarmed', flush=True)
                    return
                continue
            now = msg.time_boot_ms * 0.001
            if start is None:
                start = now
            t = now - start - 11
            if mode == 'land':
                continue
            phase, x, y, z, yaw = target(t)
            link.mav.set_position_target_local_ned_send(
                msg.time_boot_ms, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0x9f8, x, y, z, 0, 0, 0, 0, 0, 0, yaw, 0)
            if t >= -2 and mode == 'wait':
                command('commander mode offboard')
                mode = 'offboard'
            if t >= 0 and mode == 'offboard':
                command('commander arm')
                mode = 'flight'
            if t >= 0:
                writer.writerow([now, phase, x, y, z, yaw])
            if t > 7 and (not armed or msg.z > -0.4):
                raise RuntimeError('No sustained takeoff, inspect px.log')
            if t >= 69:
                command('commander land')
                mode = 'land'
    raise RuntimeError('Flight did not finish')
