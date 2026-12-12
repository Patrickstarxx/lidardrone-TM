"""Offline estimator audit. Only this script aligns estimates with truth."""
import csv
import json
from pathlib import Path
import sys

import numpy as np
import rosbag
from sensor_msgs.point_cloud2 import read_points
from timed import NS, Pair, FIELDS

TRUTH = '/evaluation/truth'
ODOM = '/delivery_sim/lio/odom'
CLOUD = '/delivery_sim/lio/cloud'
RAW = NS + 'raw/cloud'
SCAN = NS + 'timed'
IMU = NS + 'imu'
RAW_IMU = NS + 'raw/imu'
frames = {TRUTH: 'world', ODOM: 'camera_init', CLOUD: 'camera_init',
          RAW: 'lidar_link', SCAN: 'lidar_link', IMU: 'imu_link', RAW_IMU: 'imu_link'}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def xyz(v):
    return v.x, v.y, v.z


def audit(path):
    mounted = path.with_name('iris_limits.json').exists()
    if mounted:
        from iris_score import evaluate, surface_fraction
    fractions = []
    publishers, subscribers, _ = json.loads(path.with_name('graph.json').read_text())
    publishers = dict(publishers)
    for topic, source in [(SCAN, '/timed_sensors'), (IMU, '/timed_sensors'),
                          (RAW, '/gazebo'), (RAW_IMU, '/gazebo'), (TRUTH, '/gazebo'),
                          (ODOM, '/sensor_lio'), (CLOUD, '/sensor_lio')]:
        require(publishers[topic] == [source], (topic, publishers[topic]))
    for node, allowed in [('/sensor_lio', {SCAN, IMU, '/clock'}),
                          ('/timed_sensors', {RAW, RAW_IMU, '/clock'})]:
        inputs = {k for k, names in subscribers if node in names}
        require(inputs == allowed, (node, inputs))
    stamps = {k: [] for k in frames}
    poses = {ODOM: [], TRUTH: []}
    accelerations = {}
    pair = Pair()
    pending = {}
    ends = []
    widths = []
    with rosbag.Bag(str(path)) as bag:
        for key, msg, t in bag:
            ns = t.to_nsec()
            require(t == msg.header.stamp and ns > 0 and msg.header.frame_id == frames[key],
                    (key, msg.header))
            stamps[key].append(ns)
            if key in poses:
                pose = msg.pose.pose
                q = pose.orientation
                values = (*xyz(pose.position), *xyz(q), q.w)
                require(np.isfinite(values).all() and abs(np.linalg.norm(values[3:])-1) < .001,
                        (key, ns, values))
                if key == ODOM:
                    require(msg.child_frame_id == 'body', msg.child_frame_id)
                poses[key].append(values[:3])
            elif key in (RAW_IMU, IMU):
                values = (*xyz(msg.linear_acceleration), *xyz(msg.angular_velocity))
                require(np.isfinite(values).all(), (key, ns))
                if key == IMU:
                    require(msg.orientation_covariance[0] == -1, 'attitude leaked')
                accelerations.setdefault(ns, {})[key] = values
            elif key == SCAN:
                schema = [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
                require(schema == [(f.name, f.offset, f.datatype, f.count) for f in FIELDS]
                        and msg.width > 500, 'invalid timed schema')
                pending[ns] = msg
            elif key == RAW:
                expected = pair(msg)
                if expected is not None:
                    start = expected.header.stamp.to_nsec()
                    actual = pending.pop(start)
                    require(actual.data == expected.data, ('raw mismatch', start))
                    # Verify the encoded exposure times independently of Pair.
                    pts = np.array(list(read_points(actual)))
                    require(np.isfinite(pts).all() and (pts[:, 5] <= 32).all(), 'bad point')
                    dt = (ns-start)*1e-9
                    require(.045 <= dt <= .055 and pts[0, 4] == 0 and
                            np.allclose(pts[:, 4], np.where(pts[:, 1] < 0, 0., dt), atol=2e-9)
                            and abs(pts[-1, 4]-dt) < 2e-9, 'wrong exposure time')
                    ends.append(ns)
            elif key == CLOUD:
                require(msg.width > 500 and msg.height == 1, 'empty registered cloud')
                widths.append(msg.width)
                points = np.array(list(read_points(msg, ('x', 'y', 'z'))))
                if mounted:
                    fractions.append(surface_fraction(points))
                require(len(points) == msg.width and np.isfinite(points).all(), 'bad registered XYZ')
    require(not pending, 'missing raw exposure')
    for ns in stamps[IMU]:
        require(accelerations[ns][IMU] == accelerations[ns][RAW_IMU], ('IMU mismatch', ns))
    for key, times in stamps.items():
        limit = .012 if key in (IMU, RAW_IMU) else .03 if key == TRUTH else .16
        require(len(times) > 90 and times[0] < 1.5e9 and times[-1] >= 10.8e9 and
                np.all(np.diff(times) > 0) and max(np.diff(times)) <= limit*1e9,
                ('coverage', key, len(times), times[:1], times[-1:]))
    require(stamps[ODOM] == stamps[CLOUD], 'odometry and cloud stamps differ')
    require(all(min(abs(t-e) for e in ends) <= 10 for t in stamps[ODOM]), 'scan end mismatch')
    if mounted:
        return evaluate(path, stamps, widths, accelerations, min(fractions))
    truth_t = np.array(stamps[TRUTH])*1e-9
    time = np.array(stamps[ODOM])*1e-9
    require(truth_t[0] <= time[0] and time[-1] <= truth_t[-1], 'unbracketed truth')
    truth = np.column_stack([np.interp(time, truth_t, col) for col in np.array(poses[TRUTH]).T])
    estimate = np.array(poses[ODOM])
    aligned = estimate - estimate[0] + truth[0]
    errors = np.linalg.norm(aligned - truth, axis=1)
    with path.with_name('aligned.csv').open('w') as out:
        writer = csv.writer(out)
        writer.writerow('time_s truth_x truth_y truth_z lio_x lio_y lio_z aligned_x aligned_y aligned_z error_m'.split())
        writer.writerows(np.column_stack((time, truth, estimate, aligned, errors)))
    moving = (time >= 3.) & (time <= 8.75)
    rest = aligned[time >= 9.]
    delta = truth[-1] - truth[0]
    result = dict(counts={k: len(v) for k, v in stamps.items()},
                  first_s=time[0], last_s=time[-1], min_registered_points=min(widths),
                  origin_translation_m=(truth[0]-estimate[0]).tolist(),
                  truth_delta_m=delta.tolist(), estimated_delta_m=(estimate[-1]-estimate[0]).tolist(),
                  rmse_m=np.sqrt(np.mean(errors**2)),
                  moving_rmse_m=np.sqrt(np.mean(errors[moving]**2)),
                  peak_m=errors.max(), final_m=errors[-1],
                  rest_drift_m=np.max(np.linalg.norm(rest-rest[0], axis=1)))
    result['pass'] = bool(delta[0] > 1 and delta[1] > .75 and result['moving_rmse_m'] <= .1
                          and result['peak_m'] <= .2 and result['final_m'] <= .1
                          and result['rest_drift_m'] <= .05)
    return result


if __name__ == '__main__':
    path = Path(sys.argv[1])
    try:
        result = audit(path)
    except Exception as error:
        path.with_name('result.json').write_text(json.dumps({'pass': False, 'error': str(error)}))
        raise
    report = json.dumps(result, indent=2, allow_nan=False)
    path.with_name('result.json').write_text(report + '\n')
    print(report)
    sys.exit(0 if result['pass'] else 1)
