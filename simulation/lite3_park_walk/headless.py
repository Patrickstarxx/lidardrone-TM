"""Stop just the gzserver launched by this command once the log is complete."""
import os
import signal
import subprocess
import time
from pathlib import Path

log=Path("lite3.csv")
proc=subprocess.Popen(["gzserver","--seed","42","--iters","11040","--verbose",str(Path("lite3_park.world").resolve())])
try:
    deadline=time.monotonic()+120
    while time.monotonic()<deadline:
        if log.exists() and log.stat().st_size>1024:
            with log.open("rb") as f:
                f.seek(-1024,os.SEEK_END)
                if b"\n11.04000000," in f.read():
                    break
        if proc.poll() is not None:
            raise RuntimeError("Gazebo stopped before the last sample")
        time.sleep(.1)
    else:
        raise TimeoutError("missing 11.040 s sample")
finally:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

