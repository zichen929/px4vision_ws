"""Compare the SITL reference, Gazebo truth, Vicon and EKF2 in NED."""
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog
from scipy.spatial.transform import Rotation


def analyze(run):
    ref = np.genfromtxt(run / 'reference.csv', names=True, delimiter=',', encoding='utf8', dtype=None)
    log, = (run / 'log').glob('*/*.ulg')
    ulog = ULog(str(log))
    data = ulog.get_dataset
    t = ref['seconds']
    if ref['phase'][-1] != 'hold':
        raise ValueError('Incomplete test trajectory')

    flags = data('estimator_status_flags').data
    active = (flags['timestamp'] >= t[0]*1e6) & (flags['timestamp'] <= t[-1]*1e6)
    if not active.any() or not flags['cs_ev_pos'][active].all():
        raise ValueError('Missing continuous external horizontal position fusion')
    for key in ['gnss_pos', 'gnss_vel', 'gnss_yaw', 'gps_hgt', 'opt_flow', 'aux_gpos']:
        if flags['cs_' + key].any():
            raise ValueError(f'Unexpected aiding source: {key}')
    if ulog.initial_parameters['EKF2_EV_CTRL'] == 11:
        for key in ['ev_yaw', 'ev_hgt']:
            if not flags['cs_' + key][active].all():
                raise ValueError(f'Interrupted fusion: {key}')
    status = data('vehicle_status').data
    if not (status['arming_state'] == 2).any() or status['arming_state'][-1] == 2:
        raise ValueError('Missing arm/disarm sequence')
    landed = data('vehicle_land_detected').data['landed']
    if landed.all() or not landed[-1]:
        raise ValueError('Missing takeoff/landing sequence')

    def sample(topic, keys, stamp='timestamp_sample'):
        d = data(topic).data
        ts = d[stamp] * 1e-6
        if t[0] < ts[0] or t[-1] > ts[-1]:
            raise ValueError(f'{topic} does not cover the trajectory')
        return np.column_stack([np.interp(t, ts, d[key]) for key in keys])

    def attitude(topic):
        return Rotation.from_quat(sample(topic, ['q[1]', 'q[2]', 'q[3]', 'q[0]']))

    state = ['x', 'y', 'z', 'vx', 'vy', 'vz']
    truth = sample('vehicle_local_position_groundtruth', state)
    est = sample('vehicle_local_position', state)
    ev = sample('vehicle_visual_odometry', ['position[0]', 'position[1]', 'position[2]'])
    rot = attitude('vehicle_attitude_groundtruth')
    target = np.column_stack([ref[k] for k in state[:3]])
    errors = {
        'EKF position (m)': np.linalg.norm(est[:, :3] - truth[:, :3], axis=1),
        'EKF velocity (m/s)': np.linalg.norm(est[:, 3:] - truth[:, 3:], axis=1),
        'EKF attitude (deg)': np.degrees((rot.inv()*attitude('vehicle_attitude')).magnitude()),
        'Vicon position (m)': np.linalg.norm(ev - truth[:, :3], axis=1),
        'tracking (m)': np.linalg.norm(target - truth[:, :3], axis=1),
        'yaw tracking (deg)': np.degrees(np.angle(np.exp(1j*(rot.as_euler('ZYX')[:, 0]-ref['yaw'])))),
    }
    for phase in dict.fromkeys(ref['phase']):
        mask = ref['phase'] == phase
        print(phase, 'RMSE', ' '.join(f'{k}={np.sqrt(np.mean(v[mask]**2)):.5f}'
                                      for k, v in errors.items()))

    fig, axes = plt.subplots(4, 1, figsize=(11, 9), sharex=True, layout='constrained')
    for i, label in enumerate(['North (m)', 'East (m)', 'Down (m)']):
        for values, name in [(target, 'Command'), (truth, 'Gazebo'), (ev, 'Vicon'), (est, 'EKF2')]:
            axes[i].plot(t-t[0], values[:, i], label=name, lw=1.2)
        axes[i].set_ylabel(label)
    axes[0].legend(ncol=4)
    axes[3].plot(t-t[0], errors['tracking (m)'])
    axes[3].set_ylabel('3D error (m)')
    axes[3].set_xlabel('Time from arm request (s)')
    fig.savefig(run / 'tracking.png', dpi=150)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    analyze(parser.parse_args().run)
