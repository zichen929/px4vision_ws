"""Start a private GNSS-denied PX4 Vision SITL session from a sourced ROS shell."""
import argparse
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[2]
PX4 = ROOT / 'px4/PX4-Autopilot'
BUILD = PX4 / 'build/px4_sitl_default'
PARAM_DIR = ROOT / 'px4/params/sitl'
PROFILES = ('vicon_xy', 'vicon_pose')


def load_params(profile):
    params = {}
    for name in ('common', profile):
        path = PARAM_DIR / f'{name}.params'
        for number, line in enumerate(path.read_text().splitlines(), 1):
            entry = line.partition('#')[0].strip()
            if not entry:
                continue
            if not re.fullmatch(r'[A-Z][A-Z0-9_]*\s+[+-]?\d+(?:\.\d+)?', entry):
                raise ValueError(f'{path}:{number}: expected PARAM_NAME numeric_value')
            key, value = entry.split()
            params[f'PX4_PARAM_{key}'] = value
    return params


def prepare(run, profile):
    models = PX4 / 'Tools/simulation/gz/models'
    shutil.copytree(models / 'px4vision', run / 'px4vision')
    sdf = run / 'px4vision/model.sdf'
    text, count = re.subn(r'<sensor name="navsat_sensor"[^>]*>.*?</sensor>',
                          '', sdf.read_text(), flags=re.S)
    if count != 1 or 'type="navsat"' in text:
        raise RuntimeError('Unexpected NavSat configuration')
    sdf.write_text(text)
    # Preserve the original resource path for meshes and other world assets.
    env = (BUILD / 'rootfs/gz_env.sh').read_text()
    (run / 'gz_env.sh').write_text(env + f'\nexport PX4_GZ_MODELS="{run}"\n')
    return load_params(profile)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', choices=PROFILES, default='vicon_pose',
                        help='Vicon fusion profile (default: %(default)s)')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--flight', action='store_true', help='run the shared tracking test')
    args = parser.parse_args()
    run = Path(tempfile.mkdtemp(prefix=f'vision-{args.profile}-'))
    print('Run directory:', run, flush=True)
    params = prepare(run, args.profile)
    os.environ.update(GZ_PARTITION=run.name, GZ_IP='127.0.0.1', ROS_DOMAIN_ID='93',
                      ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    if args.gui:
        os.environ.pop('HEADLESS', None)
    else:
        os.environ['HEADLESS'] = '1'
    children = []

    def start(name, *command, **kwargs):
        with (run / (name + '.log')).open('w') as log:
            proc = subprocess.Popen(command, cwd=run, stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True, **kwargs)
        children.append(proc)
        return proc

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        start('agent', 'MicroXRCEAgent', 'udp4', '-p', '18943')
        start('bridge', 'ros2', 'launch', 'vicon_simulator', 'vicon_simulator.launch.py')
        start('px', BUILD / 'bin/px4', BUILD / 'etc', stdin=subprocess.PIPE,
              env=dict(os.environ, **params, PX4_SIM_MODEL='gz_px4vision',
                       PX4_UXRCE_DDS_PORT='18943'))
        if args.flight:
            subprocess.run([sys.executable, ROOT / 'scripts/offboard/flight.py',
                            '--connection', 'udpin:127.0.0.1:14540', '--frame', 'local',
                            '--run', run, '--execute'], check=True)
        else:
            print('Ctrl+C to stop', flush=True)
            while all(p.poll() is None for p in children):
                time.sleep(1)
            raise RuntimeError(f'Process exited, inspect {run}')
    except KeyboardInterrupt:
        print('Stopping simulation')
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        for p in reversed(children):
            if p.poll() is None and p.stdin:
                try:
                    p.stdin.write(b'shutdown\n')
                    p.stdin.flush()
                except BrokenPipeError:
                    pass
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    pass
            if p.stdin:
                subprocess.run(['gz', 'service', '-s', '/server_control',
                                '--reqtype', 'gz.msgs.ServerControl', '--reptype', 'gz.msgs.Boolean',
                                '--timeout', '1500', '--req', 'stop: true'], stdout=subprocess.DEVNULL)
            try:
                os.killpg(p.pid, signal.SIGINT)
                p.wait(timeout=5)
                # Gazebo can outlive the PX4 process that launched it.
                for _ in range(20):
                    os.killpg(p.pid, 0)
                    time.sleep(0.1)
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)


if __name__ == '__main__':
    main()
