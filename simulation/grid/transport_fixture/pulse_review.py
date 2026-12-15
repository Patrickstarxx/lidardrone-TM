"""Validate the pure Gazebo control/late pulse comparisons against native events."""
import argparse
import csv
import errno
import json
from pathlib import Path
from statistics import median

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("run", type=Path)
base = parser.parse_args().run


def rows(path, label=False):
    with path.open(newline="") as f:
        return [{k: (v if label and k == "tag" else int(v)) for k, v in r.items()}
                for r in csv.DictReader(f)]


def ms(v):
    return v / 1e6


def passes(case, active):
    samples = rows(base / f"pulse-{case}.csv")
    events = rows(base / f"native-{case}.csv", True)
    packs = {}
    waits, broadcasts = [], []
    tids = {r["tid"] for r in events if r["tag"] == "W"}
    if len(tids) != 1:
        parser.error(f"{case}: wait thread missing or ambiguous")
    manager, = tids
    for r in sorted(events, key=lambda r: r["ns"]):
        key = r["tid"], r["tag"].upper()
        if r["tag"].isupper():
            if key in packs:
                parser.error(f"{case}: second entry without return")
            packs[key] = r
        else:
            entry = packs.pop(key, None)
            if entry is None or entry["cond"] != r["cond"]:
                parser.error(f"{case}: unmatched return")
            (waits if r["tag"] == "w" else broadcasts).append((entry, r))
    if packs or len(samples) != 60 or any(
        r["seq"] != i or r["count"] != 1 or
        not 0 < r["begin_ns"] <= r["end_ns"] <= r["release_ns"] or
        r["callback_ns"] < r["begin_ns"] or
        (bool(r["pulse_begin_ns"]) != bool(r["pulse_end_ns"])) or
        (r["pulse_begin_ns"] and not (active and
         r["release_ns"] <= r["wait_seen_ns"] <= r["pulse_begin_ns"] <= r["pulse_end_ns"]))
        for i, r in enumerate(samples)
    ):
        parser.error(f"{case}: incomplete or invalid native/sequence trace")
    delays = [ms(r["callback_ns"] - r["end_ns"]) for r in samples]
    proven = []
    native_spans = []
    for r in samples:
        seen, release, cb = (r[k] for k in ("wait_seen_ns", "release_ns", "callback_ns"))
        begin, end = r["pulse_begin_ns"], r["pulse_end_ns"]
        if not seen or seen > cb:
            continue
        candidate = [(w0, w1) for w0, w1 in waits if release <= w0["ns"] <= seen
                     <= w1["ns"] <= cb and w1["tid"] == manager]
        if len(candidate) != 1:
            continue
        w0, w1 = candidate[0]
        span = ms(w1["ns"] - w0["ns"])
        if active:
            found = [(b0, b1) for b0, b1 in broadcasts
                     if begin and begin <= b0["ns"] <= min(end, w1["ns"])
                     and b0["ns"] <= b1["ns"] <= end and b1["value"] == 0
                     and b0["cond"] == w0["cond"] and b0["tid"] != manager]
            if len(found) != 1 or w1["value"] != 0 or not 0 < span < 80:
                continue
        elif w1["value"] != errno.ETIMEDOUT or not 90 <= span <= 110:
            continue
        native_spans.append(span)
        proven.append(ms(cb - r["end_ns"]))
    return dict(messages=len(samples), median_latency_ms=median(delays),
                max_latency_ms=max(delays), bucket_95_to_110=sum(95 <= d <= 110 for d in delays),
                kernel_wait_seen=sum(bool(r["wait_seen_ns"]) for r in samples),
                pulses_sent=sum(bool(r["pulse_begin_ns"]) for r in samples),
                exact_native_pairs=len(proven), excluded_from_native_claim=len(samples)-len(proven),
                paired_median_latency_ms=median(proven) if proven else None,
                paired_median_wait_ms=median(native_spans) if proven else None)


print(json.dumps({f"{mode}-{arm}": passes(f"{mode}-{arm}", arm == "late")
                  for mode in ("async", "blocking") for arm in ("control", "late")}, indent=2))
