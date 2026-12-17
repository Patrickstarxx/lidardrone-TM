"""Audit live scans against raw rays, odometry, and the recorded native occupancy."""
from bisect import bisect_left
import csv
from hashlib import sha256
from math import ceil
from pathlib import Path

import numpy as np
import yaml

from . import channels as ch
from .control import FRAME, require
from .obstacle_map import inflated_slice
from .rays import Rays, SENSOR, obstacle_returns, pose_sample, scan_times
from .review_detour import PassageEvidence


def grid_cells(points, grid):
    """Reproduce GridMap::cloudCallback's stencil for the single-layer local fixture.

    No obstacle model. The scanned surfaces in this small scene lie within the local
    update range. This replay only compares recorded inputs and outputs, never feeds ROS.
    """
    r = grid["resolution"]
    require(grid["map_size_z"] == r, "expected single ground layer")
    step = ceil(grid["obstacles_inflation"]/r)
    xyz = points.astype(float)
    z = xyz[:, 2, None] + r*np.arange(-1, 2)
    layer = np.floor((z-grid["ground_height"])*(1/r)) == 0
    xy = xyz[layer.any(axis=1), :2]
    half = np.array([grid["map_size_x"], grid["map_size_y"]])/2
    offsets = r*np.arange(-step, step+1)
    indices = np.floor((xy[:, :, None]+offsets+half[:, None])*(1/r)).astype(int)
    indices -= np.rint(half/r).astype(int)[:, None]
    return {(x, y) for xx, yy in np.unique(indices, axis=0) for x in xx for y in yy}


def pcd(path, points):
    with open(path, "w") as out:
        out.write("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n")
        out.write(f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n")
        np.savetxt(out, points, fmt="%.9g")


class LidarEvidence(PassageEvidence):
    def __init__(self, task):
        super().__init__(task)
        self.rays = Rays()
        self.poses = {}
        self.timing = {}
        self.verified = set()
        self.raw, self.local, self.world = {}, {}, {}
        self.received = {}
        self.maps = []
        prefix = ch.EGO+"/grid_map/"
        params = yaml.safe_load(Path("params.yaml").read_text())
        self.grid = {k[len(prefix):]: v for k, v in params.items() if k.startswith(prefix)}

    def odometry(self, msg):
        sample = pose_sample(msg)
        self.poses[sample[0]] = sample

    def cloud(self, topic, msg, stamp):
        ns = msg.header.stamp.to_nsec()
        if topic == ch.TIMING:
            tag, ns = scan_times(msg)
            require(ns not in self.timing, "duplicate ray measurement time")
            self.timing[ns] = tag
            return
        if topic == ch.RAW:
            require(ns not in self.raw, "duplicate laser timestamp")
            self.raw[ns] = self.rays.raw(msg)
            return
        require(msg.header.frame_id == (SENSOR if topic == ch.HITS else FRAME), "cloud frame")
        if topic == ch.INFLATED:
            if msg.width == 0 and not self.maps:
                return
            cells = inflated_slice(msg, self.box)
            require(cells, "empty native ground occupancy")
            self.maps.append((stamp, cells))
        else:
            target = self.world if topic == ch.LIVE else self.local
            require(msg.height == 1 and msg.point_step == 12 and not msg.is_bigendian and
                    ns not in target and len(msg.data) == msg.width*12, "bad scan layout or stamp")
            target[ns] = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 3)
            if topic == ch.HITS:
                return
            self.received[ns] = stamp
        self.sources[topic].append(stamp)
        self.history.append((stamp, topic, msg.width*msg.height, sha256(msg.data).hexdigest()))

    def scans(self, start, end):
        """Match by sensor stamp, not message delivery order."""
        times = sorted(self.poses)
        measured = {ns for ns, tag in self.timing.items() if tag in self.raw}
        require(len(set(self.timing.values())) == len(self.timing), "repeated block_laser tag")
        stamps = sorted(self.world.keys() & self.local.keys() & measured)
        active = {ns for ns in self.world.keys() | self.local.keys() | self.timing.keys()
                  if start <= ns*1e-9 <= end}
        require(active and active.issubset(stamps), "unpaired raw/time/points/world during delivery")
        rows, local_xyz, ray_ids, world_xyz = [], [], [], []
        for ns in stamps:
            i = bisect_left(times, ns)
            if not (times[0] <= ns <= times[-1]):
                require(ns not in active, "scan outside odometry interval")
                continue
            t0, t1 = times[max(0, i-1)], times[i]
            tag = self.timing[ns]
            local, ids = self.raw[tag]
            require(np.array_equal(local, self.local[ns]), "local cloud differs from raw rays")
            world = self.rays.register(local, self.poses[t0], self.poses[t1], ns)
            require(np.array_equal(obstacle_returns(world), self.world[ns]),
                    "planner input does not match raw rays + P3D")
            local_xyz.append(local)
            ray_ids.append(ids)
            world_xyz.append(self.world[ns])
            rows.append((ns, tag, t0, t1, len(local), len(self.world[ns])))
            self.verified.add(ns)
        with open("scans.csv", "w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(["scan_ns", "raw_ns", "pose_left_ns", "pose_right_ns",
                             "valid_returns", "planner_points"])
            writer.writerows(rows)
        ns, tags, _, _, local_n, world_n = np.asarray(rows, dtype=np.int64).T
        np.savez_compressed("clouds.npz", stamp_ns=ns, raw_ns=tags, ray_id=np.concatenate(ray_ids),
                            local_xyz=np.vstack(local_xyz), world_xyz=np.vstack(world_xyz),
                            local_offsets=np.r_[0, np.cumsum(local_n)],
                            world_offsets=np.r_[0, np.cumsum(world_n)])
        distinct = len({sha256(self.world[t]).digest() for t in active})
        require(distinct > 1 and max(np.diff(ns)) < 1_000_000_000, "frozen/interrupted laser")
        return dict(verified_scans=len(ns), active_scans=len(active), distinct_active_clouds=distinct,
                    raw_to_measurement_ns=[int(min(ns-tags)), int(max(ns-tags))],
                    valid_returns=int(sum(local_n)), planner_points=int(sum(world_n)),
                    max_scan_gap_s=float(max(np.diff(ns))*1e-9))

    def match_maps(self, start, end):
        # Native PCL output is unstamped. Match a recent measured scan by the
        # complete set of cells. A matching set does not identify a unique scan.
        recent = {ns: grid_cells(self.world[ns], self.grid) for ns in sorted(self.verified)
                  if self.world[ns].size}
        stamps = list(recent)
        matches = []
        before = None
        for receipt, cells in self.maps:
            if receipt > end:
                break
            i = bisect_left(stamps, round((receipt-.25)*1e9))
            j = bisect_left(stamps, round(receipt*1e9)+1)
            matched = next((ns for ns in reversed(stamps[i:j])
                            if self.received[ns] <= receipt and cells == recent[ns]), None)
            matches.append((receipt, len(cells), matched))
            if matched and receipt < start:
                before = receipt, cells, matched
        with open("map_matches.csv", "w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(["map_bag_s", "occupied_cells", "matching_scan_ns", "world_bag_s"])
            for t, size, ns in matches:
                writer.writerow([t, size, ns, self.received.get(ns)])
        require(before, "no pre-goal occupancy reproduced from measured returns")
        receipt, self.cells, ns = before
        self.points = self.world[ns]
        pcd("before_goal.pcd", self.points)
        pcd("before_goal_local.pcd", self.local[ns])
        active = [ns for t, _, ns in matches if start <= t <= end]
        return dict(before_goal_scan_ns=ns, before_goal_map_s=receipt,
                    maps_through_arrival=len(matches), matching_maps=sum(bool(m[2]) for m in matches),
                    active_maps=len(active), matching_active_maps=sum(map(bool, active)),
                    distinct_maps=len({frozenset(cells) for t, cells in self.maps if start <= t <= end}))

    def verify(self, phys, samples, truth, task, start, end):
        scan = self.scans(start, end)
        scan.update(self.match_maps(start, end))
        result = super().verify(phys, samples, truth, task, start, end)
        for label, t in (("crossing", result["physics"]["center_cross_s"]), ("arrival", end)):
            ns = min(self.verified, key=lambda x: abs(x*1e-9-t))
            pcd(label+".pcd", self.world[ns])
            scan[label+"_scan_ns"] = ns
        return dict(**result, lidar=scan)
