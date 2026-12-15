"""Join exact IMU sequence numbers to the Gazebo native transport wait trace."""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
import csv
import errno
import json
from pathlib import Path
import statistics

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("run", type=Path)
base = p.parse_args().run


def records(name, raw=False):
    with (base / name).open(newline="") as f:
        rows = [{k: (v if raw and k == "tag" else int(v))
                 for k, v in r.items()} for r in csv.DictReader(f)
                if None not in r and None not in r.values()]
    if not rows:
        p.error(f"no samples in {name}")
    return rows


def by_seq(rows, field):
    out = {}
    duplicates = set()
    for row in rows:
        seq = row[field]
        if seq in out:
            if any(row[k] != out[seq][k] for k in rows[0] if
                   k in ("sim_us", "publish_begin_ns", "publish_end_ns", "imu_enter_ns")):
                duplicates.add(seq)
        else:
            out[seq] = row
    return {k: v for k, v in out.items() if k not in duplicates}, len(duplicates)


def pack(native, tag):
    opened, pairs = {}, []
    for n in native:
        if n["tag"] == tag:
            opened[n["tid"], n["cond"]] = n["ns"]
        elif n["tag"] == tag.lower():
            first = opened.pop((n["tid"], n["cond"]), None)
            if first is not None and first < n["ns"]:
                pairs.append((first, n["ns"], n["tid"], n["cond"], n["value"]))
    return sorted(pairs)


tx, bad_tx = by_seq(records("imu_publish.csv"), "imu_seq")
rx, bad_rx = by_seq([r for r in records("imu_timing.csv") if r["imu_enter_ns"] > 0], "imu_seq")
native = sorted(records("native.csv", True), key=lambda r: r["ns"])
counts = Counter(n["tag"] for n in native)
waits = pack(native, "W")
notifies = pack(native, "N")
if not waits or not notifies:
    p.error("invalid native wait/broadcast coverage")
identity = {(tid, cond) for _, _, tid, cond, _ in waits}
if len(identity) != 1:
    p.error(f"ambiguous native wait identity: {len(identity)}")
transport_tid, cond = next(iter(identity))
native_first, native_last = native[0]["ns"], native[-1]["ns"]
notifies = [r for r in notifies if r[3] == cond and r[4] == 0]
start_waits = [r[0] for r in waits]
notify_start = [r[0] for r in notifies]

totals = Counter()
samples = []
for seq in sorted(tx.keys() & rx.keys()):
    a = tx[seq]
    b = rx[seq]
    if a["sim_us"]*1000 != b["sim_ns"]:
        totals["sim_time_mismatch"] += 1
        continue
    pre, post, cb = a["publish_begin_ns"], a["publish_end_ns"], b["imu_enter_ns"]
    if not native_first <= pre <= post <= native_last or not pre <= cb <= native_last:
        totals["outside_native_coverage"] += 1
        continue
    delay = (cb-post)/1e6
    totals["covered_sequences"] += 1
    if not 85 <= delay <= 130:
        continue
    totals["long_85_to_130_ms"] += 1
    # Restrict proof to same-cond successful native broadcast INSIDE the actual
    # Publish() call. Other simulator publishers often notify the same condition.
    paired_notices = [n for n in notifies[bisect_left(notify_start, pre):
                                         bisect_right(notify_start, post)]
                      if n[1] <= post and n[2] != transport_tid]
    if len(paired_notices) != 1:
        totals["long_no_unique_publish_broadcast"] += 1
        continue
    n = paired_notices[0]
    totals["long_publish_broadcast_proven"] += 1
    candidates = [w for w in waits[bisect_left(start_waits, n[1]):
                                    bisect_right(start_waits, n[1]+10_000_000)]
                  if w[4] == errno.ETIMEDOUT and 90e6 <= w[1]-w[0] <= 115e6
                  and 0 <= cb-w[1] <= 20e6]
    if len(candidates) != 1:
        totals["long_without_matching_timeout"] += 1
        continue
    w = candidates[0]
    totals["strict_proof"] += 1
    if b["lock_ns"] <= cb <= b["imu_finish_ns"] <= b["ready_ns"]:
        totals["strict_callback_in_bridge_wait"] += 1
    others = notifies[bisect_left(notify_start, w[0]):bisect_right(notify_start, w[1])]
    if others:
        totals["strict_with_another_broadcast_during_wait"] += 1
    samples.append(dict(seq=seq, sim_s=a["sim_us"]/1e6, latency_ms=delay, broadcast_tid=n[2],
                        notify_before_wait_ms=(w[0]-n[1])/1e6,
                        wait_ms=(w[1]-w[0])/1e6, timeout_to_callback_ms=(cb-w[1])/1e6))
stats = {k: statistics.median(s[k] for s in samples) for k in
         ("latency_ms", "notify_before_wait_ms", "wait_ms", "timeout_to_callback_ms")} if samples else {}
print(json.dumps(dict(
    publish_records=len(tx), receive_records=len(rx), ambiguous_publish=bad_tx,
    ambiguous_receive=bad_rx, native_counts=dict(counts), native_wait_pairs=len(waits),
    totals=dict(totals), strict_medians_ms=stats,
    strict_broadcast_threads=dict(Counter(s["broadcast_tid"] for s in samples)),
    strict_sim_s=[samples[0]["sim_s"], samples[-1]["sim_s"]] if samples else [],
    strict_samples=samples), indent=2))
