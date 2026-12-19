"""Check a PX4 link, or execute the shared position/yaw tracking experiment."""
import argparse
import csv
from pathlib import Path
import tempfile
import time

from mavlink import Vehicle
from trajectory import offset_target


def connect(vehicle, execute):
    deadline = time.monotonic() + 45
    heartbeat = 0
    while time.monotonic() < deadline:
        vehicle.receive()
        if execute and time.monotonic() >= heartbeat:
            vehicle.heartbeat()
            heartbeat = time.monotonic() + 1
        if vehicle.position is not None:
            print(f'PX4 system {vehicle.system}, local NED available, armed={vehicle.armed}', flush=True)
            return
        vehicle.link.select(0.005)
    raise TimeoutError('No PX4 heartbeat and LOCAL_POSITION_NED on the selected link')


def fly(vehicle, writer, frame):
    if vehicle.armed:
        raise RuntimeError('Expected a disarmed vehicle')
    p = vehicle.position
    origin = (p.x, p.y, p.z) if frame == 'relative' else (0., 0., 0.)
    next_send = deadline_start = time.monotonic()
    heartbeat = 0
    stage = 'warmup'
    writer.writerow(['seconds', 'phase', 'x', 'y', 'z', 'yaw', 'sent_monotonic'])
    while time.monotonic() - deadline_start < 300:
        vehicle.receive()
        now = time.monotonic()
        if now - vehicle.last_heartbeat > 4 or now - vehicle.last_position > 2:
            raise TimeoutError('Lost heartbeat or local position')
        if vehicle.pending and now - vehicle.pending[1] > 3:
            raise TimeoutError(f'No ACK for command {vehicle.pending[0]}')
        if now >= heartbeat:
            vehicle.heartbeat()
            heartbeat = now + 1
        if now < next_send:
            vehicle.link.select(min(next_send - now, 0.002))
            continue
        # Skip missed slots instead of sending a burst after a scheduling delay.
        next_send += 0.02
        if next_send <= now:
            next_send = now + 0.02
        if stage == 'land' and not vehicle.pending:
            if not vehicle.armed:
                print('Disarmed', flush=True)
                return
            continue

        # Estimate PX4 boot time between telemetry samples for ULog alignment.
        boot = vehicle.position.time_boot_ms / 1000 + now - vehicle.last_position
        # Queued USB telemetry can jump forward. Use the sender clock for the mission.
        t = now - deadline_start - 11
        phase, x, y, z, yaw = offset_target(t, origin)
        vehicle.send_target(round(boot * 1000), x, y, z, yaw)
        if stage == 'warmup' and t >= -2:
            vehicle.enter_offboard()
            stage = 'offboard'
        elif stage == 'offboard' and t >= 0:
            if vehicle.pending or not vehicle.offboard:
                raise RuntimeError('Offboard not confirmed before takeoff')
            vehicle.arm()
            stage = 'flight'
        if stage == 'flight':
            writer.writerow([boot, phase, x, y, z, yaw, time.monotonic()])
            if t > 7 and (not vehicle.armed or vehicle.position.z > p.z - 0.4):
                raise RuntimeError('No sustained takeoff')
            if t >= 69:
                vehicle.land()
                stage = 'land'
    raise TimeoutError('Flight did not finish')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--connection', required=True, help='pymavlink UDP endpoint or serial device')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--system', type=int, help='target system ID (default: discover PX4)')
    parser.add_argument('--frame', choices=['relative', 'local'], default='relative')
    parser.add_argument('--run', type=Path, help='existing output directory')
    parser.add_argument('--execute', action='store_true', help='switch to Offboard, arm and fly')
    args = parser.parse_args()
    vehicle = Vehicle(args.connection, args.baud, args.system)
    try:
        connect(vehicle, args.execute)
        if args.execute:
            run = args.run or Path(tempfile.mkdtemp(prefix='vision-flight-'))
            print('Reference:', run / 'reference.csv', flush=True)
            with (run / 'reference.csv').open('x', newline='') as file:
                fly(vehicle, csv.writer(file), args.frame)
    finally:
        vehicle.link.close()


if __name__ == '__main__':
    main()
