"""Offline only. Evaluate the recorded last spline without a ROS master."""
import sys
import numpy as np


def xyz(p):
    return np.array([p.x, p.y, p.z])


def deboor(t, p, k, x):
    i = max(k, min(len(p)-1, np.searchsorted(t, x)-1))
    d = p[i-k:i+1].astype(float)
    for r in range(1, k+1):
        for j in range(k, r-1, -1):
            l = j+i-k
            a = (x-t[l])/(t[l+k+1-r]-t[l])
            d[j] += (1-a)*(d[j-1]-d[j])
    return d[k]


def sample(t, p, k, x):
    out = []
    for _ in range(3):
        out.append(deboor(t, p, k, x))
        p = k*np.diff(p, axis=0)/(t[k+1:-1]-t[1:len(p)])[:, None]
        t, k = t[1:-1], k-1
    return np.array(out)


def expiry(end, last, tick, next_plan, same, clock_ok):
    # One event at first eligible clock sample. Never revive a stale plan.
    return (clock_ok and same and 0 <= end-last <= .15 and
            end <= tick < next_plan and tick-end <= .05)


def hold(endpoint, yaw):
    return np.array([endpoint, np.zeros(3), np.zeros(3)]), yaw, 0.


def output(state, pos):
    return [.8, .8, 0.]*state[1]+[.6, .6, .8]*(state[0]-pos)


def report(path):
    import rosbag
    prefix = '/delivery_sim/'
    names = [prefix+s for s in ('ego/planning/bspline', 'planned',
             'mavros/local_position/odom', 'mavros/setpoint_raw/local')]+['/clock']
    rows = {k: [] for k in names}
    with rosbag.Bag(path) as bag:
        for k, m, r in bag.read_messages(names):
            rows[k].append((r.to_sec(), m))
    plans, commands, odom, raw, clock = rows.values()
    times = np.array([m.clock.to_sec() for _, m in clock])
    ids = [m.traj_id for _, m in plans]
    if np.any(np.diff(times)<0) or np.any(np.diff(ids)<=0):
        raise ValueError('clock reset or nonmonotonic trajectory IDs')
    events = []
    for i, (arrival, m) in enumerate(plans):
        next_plan = plans[i+1][0] if i+1<len(plans) else np.inf
        t = np.array(m.knots)
        k = m.order
        p = np.array([xyz(q) for q in m.pos_pts])
        start = m.start_time.to_sec()
        end = start+t[-k-1]-t[k]
        if end >= next_plan:
            continue
        r, c = max(((r,c) for r,c in commands if arrival<=r<=end), key=lambda a:a[0])
        stamp = c.header.stamp.to_sec()
        tick = times[times>=end][0]
        if not expiry(end, stamp, tick, next_plan, c.trajectory_id==m.traj_id,
                      arrival<=r<=tick and abs(stamp-r)<=.05):
            raise ValueError('stale or mismatched terminal sample')
        if c.header.frame_id!='world' or not np.all(np.isfinite([c.yaw,c.yaw_dot])):
            raise ValueError('frame/yaw')
        old = np.array([xyz(v) for v in (c.position,c.velocity,c.acceleration)])
        np.testing.assert_allclose(sample(t,p,k,t[k]+stamp-start),old,atol=1e-6)
        left = sample(t,p,k,t[-k-1])
        new, yaw, rate = hold(left[0], c.yaw)
        events.append(m.traj_id)
        print(path, 'id/end/tick',m.traj_id,end,tick,'last PVA',old,
              'left PVA',left,'endpoint error',np.linalg.norm(left[0]-[9,0,1.5]),
              'yaw/rate',yaw,c.yaw_dot,rate)
        stop = min(next_plan, min((s for s,_ in commands if s>end), default=np.inf))
        pairs = []
        j = 0
        for s, u in raw:
            if not tick<=s<stop or u.type_mask!=3015:
                continue
            while j+1<len(odom) and max(odom[j+1][0], odom[j+1][1].header.stamp.to_sec())<=s:
                j += 1
            o = odom[j][1]
            if not 0<=s-o.header.stamp.to_sec()<=.10:
                raise ValueError('stale odometry')
            pos = xyz(o.pose.pose.position)
            pairs.append([xyz(u.velocity),output(old,pos),output(new,pos)])
        a = np.array(pairs)
        if not len(a) or not np.isfinite(a).all():
            raise ValueError('missing/invalid pairs')
        print('n',len(a),'actual/rebuilt/counterfactual first',a[0],
              'last',a[-1],'original RMS residual',np.mean((a[:,0]-a[:,1])**2,0)**.5,
              'delta',a[0,2]-a[0,1],'x positive to negative',
              np.sum((a[:,1,0]>0)&(a[:,2,0]<0)))
    print('plan count',len(ids),'expiry IDs',events)


if __name__ == '__main__':
    np.set_printoptions(precision=6,suppress=True)
    for path in sys.argv[1:]:
        report(path)
