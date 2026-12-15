"""Validate per-sequence records and summarize toy Gazebo transport latency."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("run", type=Path)
args = p.parse_args()
cases = {f"{mode}-{pace}": 800 for mode in ("async", "blocking")
         for pace in ("steady", "jitter")}
cases.update({"gate-async": 60, "gate-blocking": 60})
report = {}
for case, expected in cases.items():
    with (args.run / f"{case}.csv").open(newline="") as stream:
        rows = [{k: int(v) for k, v in row.items()} for row in csv.DictReader(stream)]
    if len(rows) != expected or any(
        row["seq"] != seq or row["count"] != 1 or
        not (0 < row["begin_ns"] <= row["end_ns"]) or
        row["callback_ns"] < row["begin_ns"] or
        (case.startswith("gate-") and row["release_ns"] < row["end_ns"])
        for seq, row in enumerate(rows)
    ):
        p.error(f"{case}: incomplete or invalid sequence evidence")
    delays = sorted((r["callback_ns"] - r["end_ns"]) / 1e6 for r in rows)
    report[case] = dict(n=expected, median_ms=statistics.median(delays),
                        p95_ms=delays[math.ceil(.95 * expected) - 1],
                        max_ms=delays[-1],
                        in_95_to_110_ms=sum(95 <= v <= 110 for v in delays))
print(json.dumps(report, indent=2))
