"""Join native Gazebo waits/notifications to synthetic message sequence times."""
import argparse
from collections import Counter
import csv
import errno
import json
from pathlib import Path
import statistics

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("run", type=Path)
base = parser.parse_args().run
summary = {}
for mode in ("async", "blocking"):
    with (base / f"gate-{mode}.csv").open(newline="") as f:
        samples = [{k: int(v) for k, v in r.items()} for r in csv.DictReader(f)]
    with (base / f"native-{mode}.csv").open(newline="") as f:
        rows = sorted((int(r["ns"]), int(r["tid"]), r["tag"], int(r["value"]), int(r["cond"]))
                      for r in csv.DictReader(f))
    tags = Counter(r[2] for r in rows)
    if tags["X"] or len(samples) != 60 or any(r["seq"] != i or r["count"] != 1
                                             for i, r in enumerate(samples)):
        parser.error(f"{mode}: trace overflow or incomplete samples")
    wait_tid = {tid for _, tid, tag, _, _ in rows if tag == "W"}
    if len(wait_tid) != 1:
        parser.error(f"{mode}: expected one identified native wait thread, got {wait_tid}")
    tid = next(iter(wait_tid))
    waits = []
    entered = None
    for ns, reader, tag, val, cond in rows:
        if reader != tid:
            continue
        if tag == "W":
            entered = (ns, cond)
        elif tag == "w" and entered is not None:
            waits.append((entered[0], ns, val, cond))
            entered = None
    long_count = 0
    matched_count = 0
    notified_count = 0
    notification_leads = []
    completion_lags = []
    timeout_ms = []
    for sample in samples:
        begin, end, release, cb = (sample[k] for k in
                                   ("begin_ns", "end_ns", "release_ns", "callback_ns"))
        if not 95e6 <= cb - end <= 110e6:
            continue
        long_count += 1
        same = [(a, b, cond) for a, b, val, cond in waits
                if release <= a < release + 5e6 and 0 <= cb - b <= 5e6 and
                val == errno.ETIMEDOUT and 95e6 <= b - a <= 110e6]
        if len(same) != 1:
            continue
        matched_count += 1
        a, b, cond = same[0]
        timeout_ms.append((b - a) / 1e6)
        completion_lags.append((cb - b) / 1e6)
        notices = [n for n, source, tag, rc, notified_cond in rows
                   if begin <= n < a and tag == "n" and rc == 0 and notified_cond == cond
                   and source != tid]
        if notices:
            notified_count += 1
            notification_leads.append((a - max(notices)) / 1e6)
    summary[mode] = dict(messages=len(samples), long_latency=long_count, matched_timeout=matched_count,
                         same_condition_broadcast_before_wait=notified_count,
                         trace_tag_counts=dict(tags),
                         median_timeout_ms=statistics.median(timeout_ms) if timeout_ms else None,
                         median_notify_lead_ms=statistics.median(notification_leads) if notification_leads else None,
                         median_timeout_to_callback_ms=statistics.median(completion_lags) if completion_lags else None)
print(json.dumps(summary, indent=2))
