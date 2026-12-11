#!/usr/bin/env python3
"""Test F: wheel-speed step analysis.
Usage:  python3 ~/f_analyze.py ~/tests/F-*      (one or more recording folders)
Prints final speed, tau, rise time 10-90%, overshoot and K for each trial,
and appends them to ~/tests/F_results.csv.
"""
import sys, os, glob, csv
import numpy as np
import yaml
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_bag(path):
    meta = os.path.join(path, "metadata.yaml")
    storage = "sqlite3"
    if os.path.exists(meta):
        with open(meta) as f:
            storage = yaml.safe_load(f)["rosbag2_bagfile_information"].get("storage_identifier", "sqlite3")
    r = SequentialReader()
    r.open(StorageOptions(uri=path, storage_id=storage),
           ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    data = {}
    while r.has_next():
        topic, raw, t = r.read_next()
        msg = deserialize_message(raw, get_message(types[topic]))
        data.setdefault(topic, []).append((t * 1e-9, msg))
    return data


def cross_time(t, v, level):
    """First time v reaches level (linear interpolation)."""
    idx = np.where(v >= level)[0]
    if len(idx) == 0:
        return None
    i = idx[0]
    if i == 0:
        return t[0]
    return t[i - 1] + (level - v[i - 1]) * (t[i] - t[i - 1]) / (v[i] - v[i - 1])


def analyse(path):
    name = os.path.basename(os.path.normpath(path))
    d = read_bag(path)
    cmds = [(t, m.data) for t, m in d.get("/left_wheel_velocity", []) if abs(m.data) > 1e-6]
    enc = d.get("/encoder_data", [])
    if not cmds:
        return name, "no step command in this recording (wrong message type or wheels locked?)"
    if len(enc) < 10:
        return name, "too little /encoder_data (motor board not connected?)"
    t0, cmd = cmds[0][0], abs(cmds[0][1])
    t_end = cmds[-1][0]

    # Prefer the board's own timestamps (no USB/agent jitter), shifted onto the
    # Jetson clock so they line up with the command times.
    t_hdr = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in enc])
    if np.ptp(t_hdr) > 1.0:
        enc = [enc[i] for i in np.argsort(t_hdr, kind="stable")]
        t_hdr = np.sort(t_hdr)
    t_recv = np.array([x[0] for x in enc])
    if np.all(np.diff(t_hdr) > 0) and np.median(np.diff(t_hdr)) > 0.01:
        t_abs = t_hdr + np.percentile(t_recv - t_hdr, 5)
        clock = "board"
    else:
        t_abs = t_recv
        clock = "jetson"
    t = t_abs - t0
    pos = np.array([list(m.position)[:2] for _, m in enc], dtype=float)
    # Wheel speed (rad/s) = slope of position over a 5-sample window (~0.33 s),
    # which removes the spikes that receive-time jitter causes.
    # The firmware velocity field reads ~20% low, so it isn't used.
    W = 2 if clock == "board" else 4   # wider window when only jittery Jetson times exist
    tm, spd = [], []
    for i in range(W, len(t) - W):
        tt = t[i - W:i + W + 1]
        if tt[-1] - tt[0] < 1e-3:
            continue
        pp = pos[i - W:i + W + 1]
        slope = np.polyfit(tt - tt.mean(), pp, 1)[0]
        tm.append(t[i]); spd.append(np.abs(slope))
    tm, spd = np.array(tm), np.array(spd)
    speed = spd.mean(axis=1)

    T = t_end - t0
    win = (tm >= 0) & (tm <= T)
    tw, vw = tm[win], speed[win]
    final = vw[tw >= T - 2.0].mean() if np.any(tw >= T - 2.0) else np.nan
    if not final > 0:
        return name, "wheels did not move during the step"
    tau = cross_time(tw, vw, 0.632 * final)
    t10, t90 = cross_time(tw, vw, 0.1 * final), cross_time(tw, vw, 0.9 * final)
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else np.nan
    over = max(0.0, (vw.max() - final) / final * 100)
    left_f = spd[win][tw >= T - 2.0, 0].mean()
    right_f = spd[win][tw >= T - 2.0, 1].mean()
    return name, dict(step=cmd, final=final, tau=tau, rise=rise, overshoot=over,
                      K=final / cmd, left=left_f, right=right_f, n=len(enc), clock=clock,
                      n_cmd=len(d.get("/left_wheel_velocity", [])))


def main():
    paths = []
    for a in sys.argv[1:]:
        paths += sorted(glob.glob(os.path.expanduser(a)))
    paths = [p for p in paths if os.path.isdir(p)]
    if not paths:
        print(__doc__)
        return
    out = os.path.expanduser("~/tests/F_results.csv")
    new = not os.path.exists(out)
    print(f"{'Trial':<14}{'Step':>6}{'Final':>8}{'tau s':>8}{'Rise s':>8}{'Over %':>8}{'K':>7}   left/right final")
    with open(out, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["trial", "step_rad_s", "final_rad_s", "tau_s", "rise_10_90_s", "overshoot_pct", "K"])
        for p in paths:
            name, r = analyse(p)
            if isinstance(r, str):
                print(f"{name:<14}  {r}")
                continue
            print(f"{name:<14}{r['step']:>6.2f}{r['final']:>8.3f}{r['tau']:>8.3f}{r['rise']:>8.3f}"
                  f"{r['overshoot']:>8.1f}{r['K']:>7.3f}   {r['left']:.3f}/{r['right']:.3f}  ({r['n']} enc, {r['n_cmd']} cmd msgs, {r['clock']} clock)")
            w.writerow([name, r["step"], round(r["final"], 4), round(r["tau"], 4),
                        round(r["rise"], 4), round(r["overshoot"], 2), round(r["K"], 4)])
    print(f"\nSaved to {out}")
    print("Sheet columns: Final speed -> C, tau -> D, Rise time -> F, Overshoot -> G (K fills itself).")


if __name__ == "__main__":
    main()
