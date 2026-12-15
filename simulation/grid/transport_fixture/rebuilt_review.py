"""Read exact serial numbers and checked loader records from the private Gazebo A/B."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("run", type=Path)
base = parser.parse_args().run
result = {}
for arm in ("original", "patched"):
    for mode, fixture, n in (("async", "gate", 60), ("blocking", "gate", 60),
                             ("async", "probe", 800)):
        label = f"{arm}-{mode}-{fixture}"
        if f"/{arm}-lib/libgazebo_transport.so.11" not in (base/f"{label}.loaded").read_text():
            parser.error(f"{label}: no matching runtime library")
        with (base/f"{label}.csv").open(newline="") as f:
            rows = [{k: int(v) for k, v in r.items()} for r in csv.DictReader(f)]
        if len(rows) != n or any(r["seq"] != i or r["count"] != 1 or
                                 not 0 < r["begin_ns"] <= r["end_ns"] or
                                 r["callback_ns"] < r["begin_ns"] or
                                 r.get("pulse_begin_ns", 0) or r.get("pulse_end_ns", 0)
                                 for i, r in enumerate(rows)):
            parser.error(f"{label}: incomplete or invalid messages, or pulse used")
        send = sorted((r["callback_ns"]-r["begin_ns"])/1e6 for r in rows)
        tails = sorted((r["callback_ns"]-r["end_ns"])/1e6 for r in rows)
        result[label] = dict(n=n, median_publish_start_to_callback_ms=statistics.median(send),
                             median_publish_return_to_callback_ms=statistics.median(tails),
                             p95_ms=tails[math.ceil(.95*n)-1], max_ms=tails[-1],
                             bucket_95_to_110=sum(95 <= d <= 110 for d in tails))
print(json.dumps(result, indent=2))
