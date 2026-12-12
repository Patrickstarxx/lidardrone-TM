"""Evaluate mounted motion using the predeclared world origin, never a fitted transform."""
import csv
import json
from xml.etree import ElementTree as ET

import numpy as np
import rosbag
from tf.transformations import euler_from_quaternion, quaternion_matrix

TRUTH = '/evaluation/truth'
ODOM = '/delivery_sim/lio/odom'
IMU = '/delivery_sim/sensors/imu'
INITIAL_IMU = np.array([0., 0., 1.02])


def validate_mount(path):
    mounts = json.loads(path.with_name('mounts.json').read_text())
    config = mounts['mapping']
    model = ET.parse(path.with_name('motion.world')).find("world/model[@name='iris']")
    if list(map(float, model.findtext('pose').split())) != [0, 0, 1, 0, 0, 0]:
        raise ValueError('unexpected scene start')
    for name, sensor, pos in [('imu_link', 'imu', [0, 0, .02]),
                              ('lidar_link', 'ray', [.05, 0, .30])]:
        pose = model.findtext(f"link[@name='base_link']/sensor[@type='{sensor}']/pose")
        if list(map(float, pose.split())) != pos + [0]*3 or mounts[name] != pos + [0, 0, 0, 1]:
            raise ValueError('SDF and static TF disagreement for ' + name)
    lever = np.array(mounts['imu_link'][:3])
    if (config['extrinsic_est_en'] or config['extrinsic_R'] != np.eye(3).flatten().tolist()
            or not np.allclose(config['extrinsic_T'], mounts['lidar_link'][:3] - lever)):
        raise ValueError('incorrect FAST-LIO extrinsics')
    return lever


def base_position(position, q, lever):
    return INITIAL_IMU + position - quaternion_matrix(q)[:3, :3] @ lever


def wrap(degrees):
    return (degrees + 180) % 360 - 180


def rms(a):
    return np.sqrt(np.mean(a*a))


def surface_fraction(points):
    # Independently check the six room planes after the fixed world translation.
    # Pillars and edge interpolation account for the remaining points.
    xyz = points + INITIAL_IMU
    distance = np.minimum(np.abs(xyz - [-5.9, -4.9, 0]), np.abs(xyz - [5.9, 4.9, 3]))
    return np.mean(distance.min(axis=1) < .15)


def evaluate(path, stamps, widths, accelerations, min_surface):
    lever = validate_mount(path)
    limits = json.loads(path.with_name('iris_limits.json').read_text())
    arrival = json.loads(path.with_name('arrival.json').read_text())
    counts = {k: len(v) for k, v in stamps.items()}
    if arrival['counts'] != counts or arrival['non_monotonic']:
        raise ValueError('arrival order or bag count mismatch')
    rows = {ODOM: [], TRUTH: []}
    with rosbag.Bag(str(path)) as bag:
        for topic, msg, t in bag.read_messages(topics=list(rows)):
            pose = msg.pose.pose
            v, o = pose.position, pose.orientation
            q = [o.x, o.y, o.z, o.w]
            p = np.array([v.x, v.y, v.z])
            if topic == ODOM:
                p = base_position(p, q, lever)
            rows[topic].append([t.to_sec(), *p, *euler_from_quaternion(q)])
    truth, est = np.array(rows[TRUTH]), np.array(rows[ODOM])
    ts = est[:, 0]
    if ts[0] < truth[0, 0] or ts[-1] > truth[-1, 0]:
        raise ValueError('truth does not bracket estimates')
    for data in (truth, est):
        data[:, 4:] = np.degrees(np.unwrap(data[:, 4:], axis=0))
    ref = np.column_stack([np.interp(ts, truth[:, 0], col) for col in truth[:, 1:].T])
    xyz = est[:, 1:4]
    error = xyz - ref[:, :3]
    dist = np.linalg.norm(error, axis=1)
    yaw = wrap(est[:, 6] - ref[:, 5])
    moving = (ts >= 3.) & (ts <= 8.5)
    rest = ts >= 9.
    imu_t = np.array(stamps[IMU])*1e-9
    imu = np.array([accelerations[t][IMU] for t in stamps[IMU]])
    gyro_z = np.degrees(np.trapz(imu[:, 5], imu_t))
    gravity = np.linalg.norm(imu[(imu_t > 1) & (imu_t < 2.8), :3] - [0, 0, 9.81], axis=1)
    metrics = dict(
        z_excursion_min_m=np.ptp(ref[:, 2]),
        xy_excursion_min_m=np.linalg.norm(ref[-1, :2]-ref[0, :2]),
        yaw_excursion_min_deg=np.ptp(ref[:, 5]),
        pitch_excursion_min_deg=np.ptp(ref[:, 4]),
        moving_rmse_max_m=rms(dist[moving]), peak_max_m=dist.max(), final_max_m=dist[-1],
        z_rmse_max_m=rms(error[moving, 2]), z_peak_max_m=np.max(abs(error[:, 2])),
        yaw_rmse_max_deg=rms(yaw[moving]), yaw_peak_max_deg=np.max(abs(yaw)),
        rest_drift_max_m=np.linalg.norm(xyz[rest]-xyz[rest][0], axis=1).max(),
        rest_yaw_drift_max_deg=np.max(abs(wrap(est[rest, 6]-est[rest, 6][0]))),
        truth_rest_max_m=np.linalg.norm(ref[rest, :3]-ref[rest, :3][0], axis=1).max(),
        truth_rest_yaw_max_deg=np.max(abs(wrap(ref[rest, 5]-ref[rest, 5][0]))),
        gyro_yaw_error_max_deg=abs(gyro_z - (ref[-1, 5]-ref[0, 5])),
        gravity_error_max_mps2=gravity.max())
    if metrics.keys() != limits.keys() or not np.isfinite(list(metrics.values())).all():
        raise ValueError('missing or invalid metrics')
    failed = [k for k, v in metrics.items() if (v < limits[k] if '_min_' in k else v > limits[k])]
    if min_surface < .60:
        failed.append('registered_room_fraction_below_0.60')
    with path.with_name('aligned.csv').open('w') as out:
        writer = csv.writer(out)
        writer.writerow(('time_s truth_x truth_y truth_z truth_roll_deg truth_pitch_deg truth_yaw_deg '
                         'base_x base_y base_z roll_deg pitch_deg yaw_deg error_m dz_m dyaw_deg').split())
        writer.writerows(np.column_stack((ts, ref, est[:, 1:], dist, error[:, 2], yaw)))
    return {'pass': not failed, 'failed': failed, 'counts': counts,
            'first_s': ts[0], 'last_s': ts[-1], 'min_registered_points': min(widths),
            'max_gap_s': {k: max(np.diff(v))*1e-9 for k, v in stamps.items()},
            'world_from_camera_init_translation_m': INITIAL_IMU.tolist(),
            'truth_end_xyz_rpy_deg': ref[-1].tolist(), 'base_end_xyz_rpy_deg': est[-1, 1:].tolist(),
            'rmse_m': rms(dist), 'pitch_peak_error_deg': np.max(abs(wrap(est[:, 5]-ref[:, 4]))),
            'min_room_fraction': min_surface, 'metrics': metrics, 'limits': limits}
