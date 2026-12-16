"""Read-only observer for --client. Keep physics running while the driver returns to stance."""
import csv
import json
from pathlib import Path
import time


def latest(path):
    # Read only complete 1 ms samples. The CSV is flushed every 10 ticks.
    with path.open("rb") as inp:
        fields = inp.readline().decode().strip().split(",")
        pos = inp.tell()
        inp.seek(max(pos, inp.seek(0, 2)-8192))
        lines = inp.read().split(b"\n")
    if len(lines) < 3:
        return None
    values = next(csv.reader([lines[-2].decode()]))
    if len(fields) != len(values):
        return None
    row = dict(zip(fields, values))
    return dict(t=float(row["t"]), epoch=int(row["epoch"]), state=row["state"], reason=row["reason"],
                held_s=float(row["held_s"]), command_stamp=float(row["stamp"]), support=int(row["mask"]),
                other=int(row["other"]), applied=[float(row["applied_"+k]) for k in "xyw"])


def main():
    cfg = json.loads(Path("settings.json").read_text())
    path = Path("physics.csv")
    deadline = time.monotonic()+10.
    first = None
    while time.monotonic()<deadline:
        if path.exists():
            rec = latest(path)
            if rec:
                first = first or rec
                if (rec["t"]>=first["t"]+cfg["timeout_s"] and rec["state"]=="stopped" and
                        rec["support"]==15 and not rec["other"] and
                        rec["held_s"]+1e-9>=cfg["hold_s"] and not any(rec["applied"])):
                    Path("after-client.json").write_text(json.dumps(
                        dict(first_observation=first,stopped=rec), indent=2)+"\n")
                    return
        time.sleep(.01)
    raise TimeoutError("No confirmed stable stance after client exit")


if __name__ == "__main__":
    main()
