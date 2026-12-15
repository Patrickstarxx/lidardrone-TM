"""Ordered SIGINT for the two children of the isolated transport comparison."""
import ctypes
import json
import os
from pathlib import Path
import select
import signal
import sys
import time

from perf_watch import PROC, require, scope, task


def event(name, **data):
    print(json.dumps(dict(event=name, mono_ns=time.monotonic_ns(), **data)), flush=True)


def pidfd_call(number, *args):
    # Ubuntu 20.04 Python 3.8 lacks the pidfd wrappers. Linux x86-64 syscall ABI.
    require(os.uname().machine == 'x86_64' and ctypes.sizeof(ctypes.c_void_p) == 8,
            'unsupported pidfd ABI')
    libc = ctypes.CDLL(None, use_errno=True)
    result = libc.syscall(number, *args)
    if result < 0:
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error))
    return result


def identify(role, pid, exe):
    base = PROC / str(pid)
    status = dict(line.split(':', 1) for line in (base/'status').read_text().splitlines())
    require(pid > 1 and int(status['PPid']) == 1 and os.readlink(base/'exe') == exe,
            role + ' is not the expected direct child')
    require(int(status['SigCgt'], 16) & (1 << (signal.SIGINT - 1)), role + ' lacks SIGINT handler')
    require((base/'fd/1').samefile('px4.log' if role == 'px4' else 'bag.log'),
            role + ' wrong run log')
    return dict(pid=pid, exe=exe, start_ticks=task(base)['start_ticks'])


def control(action, ws, px4, rosbag):
    allowed = scope(Path(ws))
    require(b'--transport-compare' in (PROC/'1/cmdline').read_bytes().split(b'\0'),
            'not transport comparison')
    children = dict(px4=int(px4), rosbag=int(rosbag))
    saved = Path('recorder_children.json')
    if action == 'start':
        ids = {k: identify(k, pid, allowed[k]) for k, pid in children.items()}
        with saved.open('x') as f:
            json.dump(ids, f, indent=2)
        event('start', children=ids)
        return

    ids = json.loads(saved.read_text())
    pid = children[action]
    # Pin the target before rechecking identity. Never fall back to a numeric kill.
    fd = pidfd_call(434, pid, 0)
    try:
        for role in (children if action == 'px4' else ['rosbag']):
            require(identify(role, children[role], allowed[role]) == ids[role],
                    role + ' identity changed')
        poller = select.poll()
        poller.register(fd, select.POLLIN)
        require(not poller.poll(0), action + ' already exited')
        event('send', role=action, pid=pid, signal='SIGINT')
        try:
            result = pidfd_call(424, fd, int(signal.SIGINT), None, 0)
        except OSError as exc:
            event('sent', role=action, rc=-1, errno=exc.errno)
            raise
        event('sent', role=action, rc=result)
        require(result == 0, action + ' SIGINT failed')
        # Shell timeout bounds this poll. Only the parent shell may reap the child.
        ready = poller.poll()
        require(ready and ready[0][1] & select.POLLIN, action + ' missing exit')
        event('exited', role=action, pid=pid)
    finally:
        os.close(fd)


def endpoints():
    import rosbag
    import pyulog
    (path,) = Path('sitl/log').glob('*/*.ulg')
    log = pyulog.ULog(str(path))
    ev = log.get_dataset('vehicle_visual_odometry').data
    status = log.get_dataset('vehicle_status').data
    flags = log.get_dataset('failsafe_flags').data
    with rosbag.Bag('ground.bag', 'r') as bag:
        last = {}
        for topic, msg, t in bag.read_messages(topics=['/clock', '/delivery_sim/mavros/vision_pose/pose']):
            if topic == '/clock':
                last['clock_ns'] = msg.clock.to_nsec()
            else:
                last['vision_ns'] = msg.header.stamp.to_nsec()
                last['vision_bag_ns'] = t.to_nsec()
        require(len(last) == 3, 'missing clock or vision')
        last.update(bag_end_s=bag.get_end_time(), ulog=str(path), ulog_end_us=int(log.last_timestamp),
                    ev_rx_us=int(ev['timestamp'][-1]), ev_sample_us=int(ev['timestamp_sample'][-1]),
                    preflight_pass=int(status['pre_flight_checks_pass'].sum()),
                    status_count=len(status['timestamp']), nav_states=sorted(set(map(int, status['nav_state']))),
                    global_invalid=int(flags['global_position_invalid'].sum()), flags_count=len(flags['timestamp']))
    with Path('tail_endpoints.json').open('x') as f:
        json.dump(last, f, indent=2, allow_nan=False)


if __name__ == '__main__':
    if sys.argv[1:] == ['endpoints']:
        endpoints()
    else:
        control(*sys.argv[1:])
