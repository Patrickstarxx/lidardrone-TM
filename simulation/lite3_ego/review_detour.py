"""Checks for both detours. Only observes the recorded bag and the 1 ms physics log."""
import csv
from hashlib import sha256
from math import ceil

from sensor_msgs import point_cloud2

from . import channels as ch
from .control import FRAME, PLANE, require
from .obstacle_map import check_model, inflated_slice, read_box


class PassageEvidence:
    def __init__(self, task):
        self.box = read_box(task)
        self.cells = None
        self.history = []
        self.source = ch.LIVE if "lidar" in task else ch.CLOUD
        self.sources = {self.source: [], ch.INFLATED: []}

    def model(self, msg):
        check_model(msg, self.box)

    def original_plans(self, plans, sample):
        # The first spline alone must already route around the box. Later plans
        # supersede its tail, so keep this separate from the actual server output.
        first = next(iter(plans.values()))
        n = ceil((first.end-first.start)/.01)
        initial = []
        for i in range(n+1):
            t = first.start + i*(first.end-first.start)/n
            initial.append((t, *sample(first, t)[0]))
        with open("initial_spline.csv", "w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(["stamp", "x", "y", "z"])
            writer.writerows(initial)
        counts, clear = zip(*(self.box.span_counts(p) for p in plans.values()))
        return dict(first_spline=self.box.passage(initial), spans=sum(counts),
                    spans_certified_clear=sum(clear), first_spans=counts[0],
                    first_spans_certified_clear=clear[0])

    def verify(self, phys, samples, truth, task, start, end):
        for topic, stamps in self.sources.items():
            require(stamps and stamps[0] < start and stamps[-1] > end-1., "map coverage "+topic)
            require(all(b-a < 1. for a, b in zip(stamps, stamps[1:]) if a < end),
                    "map interruption "+topic)
        require(self.sources[self.source][0] <= self.sources[ch.INFLATED][0], "map before its source")
        require("obstacle_steps" in phys.dtype.names and not phys["obstacle_steps"].any(),
                "missing contact observer or physical collision")
        direct = self.box.check_direct(truth[0, 1:4], task["goal"], self.cells)
        planned = self.box.passage((r.stamp, r.x, r.y, PLANE) for r in samples.values())
        actual = self.box.passage(truth[:, :4])
        active = phys[(phys["t"] >= start) & (phys["t"] <= end)]
        steps = self.box.passage(zip(active["t"], active["x"], active["y"], active["z"]))
        require(planned["side"] == actual["side"] == steps["side"], "plan and robot used different sides")
        with open("maps.csv", "w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(["bag_s", "topic", "points", "data_sha256"])
            writer.writerows(self.history)
        with open("occupied_xy.csv", "w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(["cell_center_x", "cell_center_y"])
            for i, j in sorted(self.cells):
                writer.writerow([(i+.5)*self.box.resolution, (j+.5)*self.box.resolution])
        return dict(direct_line_y_at_block_m=direct, cloud_points=len(self.points),
                    native_occupied_xy_cells=len(self.cells), map_ready_s=self.sources[ch.INFLATED][0],
                    trajectory=planned, gazebo=actual, physics=steps, obstacle_contact_steps=0)


class DetourEvidence(PassageEvidence):
    def __init__(self, task):
        super().__init__(task)
        self.points = {tuple(round(v, 5) for v in xyz) for xyz in self.box.points()}
        self.expected = self.box.inflated_cells()
        self.checked = set()

    def cloud(self, topic, msg, stamp):
        if msg.width == 0:
            require(topic == ch.INFLATED and not self.sources[topic], "unexpected empty map")
            return
        require(msg.header.frame_id == FRAME, "wrong cloud frame")
        digest = sha256(msg.data).hexdigest()
        if (topic, digest) not in self.checked:
            if topic == ch.CLOUD:
                points = point_cloud2.read_points(msg, field_names=("x", "y", "z"))
                raw = {tuple(round(v, 5) for v in xyz) for xyz in points}
                require(raw == self.points and len(raw) == msg.width*msg.height,
                        "cloud not from physical collision geometry")
            else:
                self.cells = inflated_slice(msg, self.box)
                require(self.cells == self.expected, "unexpected EGO occupied cells")
            self.checked.add((topic, digest))
        self.sources[topic].append(stamp)
        self.history.append((stamp, topic, msg.width*msg.height, digest))
