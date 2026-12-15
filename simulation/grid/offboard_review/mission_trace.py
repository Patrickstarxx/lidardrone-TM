"""Offline consistency checks for a normalized, synthetic mission trace only.

There is no flight/ROS interface. A consistent trace proves only the mode rule.
"""
from review import OFFBOARD, require


def check_trace(rows):
    # Phase labels describe the task, never a requested PX4 navigation mode.
    transitions = {
        "init": {"init", "confirmed"},
        "confirmed": {"confirmed", "takeoff"},
        "takeoff": {"takeoff", "route"},
        "landing": {"landing", "landed"},
        "landed": set(),
    }
    middle = {"route", "wait", "settle", "handoff", "return"}
    for phase in middle:
        transitions[phase] = middle | {"landing"}
    require(rows and rows[0]["phase"] == "init", "missing initialization")
    previous = "init"
    last = epoch = None
    for row in rows:
        phase = row["phase"]
        require(phase in transitions[previous], "phase order or missing confirmation")
        t = row["timestamp"]
        require(type(t) is int and t > 0 and (last is None or 0 < t-last < 750_000),
                "nonmonotonic or missing samples")
        last, previous = t, phase
        for key in ("native_ok", "connected", "offboard_enabled", "armed", "landed",
                    "signal_lost", "failsafe", "task_output"):
            require(type(row[key]) is bool, "invalid boolean: " + key)
        for key in ("nav_state", "nav_state_timestamp", "nav_state_user_intention"):
            require(type(row[key]) is int and row[key] >= 0, "invalid mode field")
        # A passive, disarmed default is permitted. A requested non-OFFBOARD mode is not.
        request = row["requested_mode"]
        require(request is None or (phase == "init" and type(request) is int and request == OFFBOARD),
                "forbidden mode request or forced re-entry")
        if phase == "init":
            require(not row["armed"] and row["landed"] and not row["task_output"], "task in initialization")
            continue
        require(row["nav_state"] == row["nav_state_user_intention"] == OFFBOARD
                and row["offboard_enabled"] and row["connected"]
                and not row["signal_lost"] and not row["failsafe"], "OFFBOARD loss or failsafe")
        if epoch is None:
            epoch = row["nav_state_timestamp"]
        require(0 < row["nav_state_timestamp"] == epoch <= t, "changed navigation epoch")
        if phase == "confirmed":
            require(row["native_ok"] and not row["armed"] and row["landed"] and not row["task_output"],
                    "missing disarmed PX4 confirmation")
        elif phase == "landed":
            require(row["landed"] and not row["task_output"], "missing touchdown")
        else:
            require(row["armed"], "premature disarm")
            if phase in middle:
                require(not row["landed"], "ground-only trace")
    require(previous == "landed", "incomplete mission, no landing evidence")
