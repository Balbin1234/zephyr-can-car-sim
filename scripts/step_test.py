#!/usr/bin/env python3
"""Step test for the cruise control: play the driver, record the bus, score it.

The test rig takes the driver's place: it sends CRUISE_SET (0x300) at 10 Hz
following a set-speed profile, records CHASSIS (0x200, measured speed) and
DRIVE_CMD (0x101, throttle/brake) from the bus, and for every step in the
profile reports

    rise time       10 % -> 90 % of the step
    overshoot       how far past the new set speed it went, in % of the step
    settling time   until it stays within the band (2 % of the step, at least 0.1 m/s)
    steady error    set speed - speed, averaged over the step's last 2 s

It writes a CSV of the run and a PNG plot to build/step-test/.

Needs the car and the ECU running, and nothing else sending CRUISE_SET:
    terminal 1: scripts/run.sh -- --can --no-hmi
    terminal 2: scripts/ecu-run.sh powertrain
    terminal 3: scripts/step-test.sh

Timestamps come from CLOCK_MONOTONIC on receipt, the same clock as the sim's
physics loop. (Kernel CAN timestamps use CLOCK_REALTIME, which time sync can
step in WSL.)
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

# Must match common/can/car_can.h (CAR_CAN_ID_*, scaling, invalid markers).
ID_DRIVE_CMD = 0x101
ID_CHASSIS = 0x200
ID_CRUISE_SET = 0x300
SPEED_STEP = 0.01  # m/s per raw unit
PEDAL_STEP = 0.005
CRUISE_PERIOD = 0.100  # s

DEFAULT_PROFILE = "0:0,3:20,23:10,38:0"  # t[s]:speed[m/s], ...
DEFAULT_DURATION = 48.0  # s


# --- Frames -------------------------------------------------------------------

def pack_cruise_set(speed: float) -> bytes:
    raw = round(speed / SPEED_STEP)
    if not 0 <= raw <= 65534:
        raw = 0xFFFF  # invalid marker
    return raw.to_bytes(2, "little")


def unpack_speed(data: bytes) -> float:
    raw = int.from_bytes(data[0:2], "little")
    return math.nan if raw > 65534 else raw * SPEED_STEP


def unpack_pedal(byte: int) -> float:
    return math.nan if byte > 200 else byte * PEDAL_STEP


# --- Profile ------------------------------------------------------------------

def parse_profile(text: str) -> list[tuple[float, float]]:
    """ "0:0,3:20" -> [(0.0, 0.0), (3.0, 20.0)]: from t on, the set speed is v."""
    points = []
    for item in text.split(","):
        t, v = item.split(":")
        points.append((float(t), float(v)))
    points.sort()
    if not points or points[0][0] != 0.0:
        raise ValueError("the profile must start at t=0")
    return points


def setpoint_at(profile: list[tuple[float, float]], t: float) -> float:
    value = profile[0][1]
    for start, v in profile:
        if t >= start:
            value = v
    return value


# --- Metrics ------------------------------------------------------------------

@dataclass
class StepMetrics:
    start: float  # s, when the set speed changed
    from_speed: float  # m/s, set speed before
    to_speed: float  # m/s, set speed after
    rise_time: float  # s, 10 -> 90 % of the step (nan: never got there)
    overshoot: float  # % of the step, 0 if it never went past
    settling_time: float  # s, nan: didn't settle before the next step
    steady_error: float  # m/s, set - speed over the last 2 s of the step


def step_metrics(t: list[float], v: list[float], start: float, end: float,
                 v0: float, v1: float) -> StepMetrics:
    """Score the response to a set-speed step v0 -> v1 at `start`, using the
    samples up to `end` (the next step or the end of the run)."""
    size = v1 - v0
    idx = [i for i, ti in enumerate(t) if start <= ti < end and not math.isnan(v[i])]
    if not idx or size == 0:
        return StepMetrics(start, v0, v1, math.nan, math.nan, math.nan, math.nan)

    # Progress along the step: 0 at the old set speed, 1 at the new one.
    progress = [(v[i] - v0) / size for i in idx]

    def first_time(level: float) -> float:
        for i, p in zip(idx, progress):
            if p >= level:
                return t[i]
        return math.nan

    rise = first_time(0.9) - first_time(0.1)
    overshoot = max(0.0, (max(progress) - 1.0) * 100.0)

    band = max(0.02 * abs(size), 0.1)
    settled_at = math.nan
    for k in range(len(idx) - 1, -1, -1):  # walk back to the last sample outside the band
        if abs(v[idx[k]] - v1) > band:
            if k + 1 < len(idx):
                settled_at = t[idx[k + 1]] - start
            break
    else:
        settled_at = t[idx[0]] - start  # inside the band all along

    tail = [v1 - v[i] for i in idx if t[i] >= end - 2.0]
    steady = sum(tail) / len(tail) if tail else math.nan
    return StepMetrics(start, v0, v1, rise, overshoot, settled_at, steady)


def self_test() -> int:
    """Check step_metrics() on responses with known answers."""
    failures = 0

    def check(name: str, got: float, want: float, tol: float) -> None:
        nonlocal failures
        ok = abs(got - want) <= tol
        failures += not ok
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {got:.4f} (expected {want:.4f} +- {tol})")

    dt, tau = 0.001, 1.0
    t = [i * dt for i in range(int(20 / dt))]
    # First-order lag from 0 to 10 m/s at t=0.
    v = [10.0 * (1 - math.exp(-ti / tau)) for ti in t]
    m = step_metrics(t, v, 0.0, 20.0, 0.0, 10.0)
    check("first order: rise time = tau ln 9", m.rise_time, tau * math.log(9), 0.002)
    check("first order: overshoot 0 %", m.overshoot, 0.0, 1e-9)
    check("first order: settling (2 %) = tau ln 50", m.settling_time, tau * math.log(50), 0.002)
    check("first order: steady error 0", m.steady_error, 0.0, 1e-6)

    # The same downwards (20 -> 10): the metrics must not care about direction.
    v = [20.0 - 10.0 * (1 - math.exp(-ti / tau)) for ti in t]
    m = step_metrics(t, v, 0.0, 20.0, 20.0, 10.0)
    check("downward step: rise time", m.rise_time, tau * math.log(9), 0.002)
    check("downward step: settling", m.settling_time, tau * math.log(50), 0.002)

    # Second order, zeta = 0.5, wn = 2: overshoot exp(-pi z / sqrt(1 - z^2)) = 16.3 %.
    z, wn = 0.5, 2.0
    wd = wn * math.sqrt(1 - z * z)
    phi = math.acos(z)
    v = [10.0 * (1 - math.exp(-z * wn * ti) * math.sin(wd * ti + phi) / math.sqrt(1 - z * z))
         for ti in t]
    m = step_metrics(t, v, 0.0, 20.0, 0.0, 10.0)
    check("second order: overshoot", m.overshoot, 100 * math.exp(-math.pi * z / math.sqrt(1 - z * z)),
          0.05)

    # A P controller's offset: settles at 9.5 instead of 10.
    v = [9.5 * (1 - math.exp(-ti / tau)) for ti in t]
    m = step_metrics(t, v, 0.0, 20.0, 0.0, 10.0)
    check("offset: steady error 0.5 m/s", m.steady_error, 0.5, 1e-6)
    check("offset: never settles in a 0.2 m/s band", 1.0 if math.isnan(m.settling_time) else 0.0,
          1.0, 0)

    print("All checks passed" if failures == 0 else f"{failures} check(s) failed")
    return 0 if failures == 0 else 1


# --- Run ----------------------------------------------------------------------

@dataclass
class Sample:
    t: float
    set_speed: float
    speed: float
    throttle: float
    brake: float


def run(channel: str, profile: list[tuple[float, float]], duration: float) -> tuple[list[Sample], dict]:
    import can  # python-can, from scripts/requirements.txt

    bus = can.Bus(interface="socketcan", channel=channel, receive_own_messages=False,
                  can_filters=[{"can_id": i, "can_mask": 0x7FF}
                               for i in (ID_CHASSIS, ID_DRIVE_CMD, ID_CRUISE_SET)])
    stats = {"chassis": 0, "drive": 0, "foreign_cruise": 0, "drive_times": []}
    samples: list[Sample] = []
    throttle = brake = math.nan
    try:
        # Check the setup before taking over: is the car there, the ECU, a second HMI?
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            msg = bus.recv(timeout=0.1)
            if msg is None:
                continue
            stats["chassis"] += msg.arbitration_id == ID_CHASSIS
            stats["drive"] += msg.arbitration_id == ID_DRIVE_CMD
            stats["foreign_cruise"] += msg.arbitration_id == ID_CRUISE_SET
        problems = []
        if stats["chassis"] == 0:
            problems.append("no CHASSIS frames: start the sim (scripts/run.sh -- --can --no-hmi)")
        if stats["drive"] == 0:
            problems.append("no DRIVE_CMD frames: start the ECU (scripts/ecu-run.sh powertrain)")
        if stats["foreign_cruise"]:
            problems.append("someone else sends CRUISE_SET: start the sim with --no-hmi")
        if problems:
            raise SystemExit("step-test: " + "\n           ".join(problems))
        stats = {"chassis": 0, "drive": 0, "foreign_cruise": 0, "drive_times": []}

        print(f"Running for {duration:.0f} s, profile "
              + ", ".join(f"{v * 3.6:.0f} km/h at {t:g} s" for t, v in profile))
        t0 = time.monotonic()
        next_send = t0
        while True:
            now = time.monotonic()
            t = now - t0
            if t >= duration:
                break
            if now >= next_send:
                bus.send(can.Message(arbitration_id=ID_CRUISE_SET, is_extended_id=False,
                                     data=pack_cruise_set(setpoint_at(profile, t))))
                next_send += CRUISE_PERIOD
            msg = bus.recv(timeout=max(0.0, next_send - time.monotonic()))
            if msg is None:
                continue
            t = time.monotonic() - t0
            if msg.arbitration_id == ID_DRIVE_CMD and len(msg.data) >= 2:
                throttle, brake = unpack_pedal(msg.data[0]), unpack_pedal(msg.data[1])
                stats["drive"] += 1
                stats["drive_times"].append(t)
            elif msg.arbitration_id == ID_CHASSIS and len(msg.data) >= 4:
                stats["chassis"] += 1
                samples.append(Sample(t, setpoint_at(profile, t), unpack_speed(msg.data),
                                      throttle, brake))
            elif msg.arbitration_id == ID_CRUISE_SET:
                stats["foreign_cruise"] += 1
        # Hand back a standstill request so the car doesn't keep going.
        bus.send(can.Message(arbitration_id=ID_CRUISE_SET, is_extended_id=False,
                             data=pack_cruise_set(0.0)))
    finally:
        bus.shutdown()
    return samples, stats


def report(samples: list[Sample], stats: dict, profile: list[tuple[float, float]],
           duration: float) -> list[StepMetrics]:
    t = [s.t for s in samples]
    v = [s.speed for s in samples]
    gaps = [b - a for a, b in zip(stats["drive_times"], stats["drive_times"][1:])]
    print(f"\nBus: {stats['chassis']} CHASSIS ({stats['chassis'] / duration:.1f}/s), "
          f"{stats['drive']} DRIVE_CMD ({stats['drive'] / duration:.1f}/s"
          + (f", longest gap {max(gaps) * 1000:.0f} ms" if gaps else "") + ")")
    if stats["foreign_cruise"]:
        print(f"WARNING: {stats['foreign_cruise']} CRUISE_SET frames from another node")

    metrics = []
    edges = profile[1:]
    for k, (start, v1) in enumerate(edges):
        v0 = profile[k][1]
        end = edges[k + 1][0] if k + 1 < len(edges) else duration
        if start >= duration:
            break
        metrics.append(step_metrics(t, v, start, end, v0, v1))

    print(f"\n{'step':>18} {'rise':>8} {'overshoot':>10} {'settling':>9} {'steady err':>11}")
    for m in metrics:
        def f(x: float, unit: str, fmt: str = ".2f") -> str:
            return "      --" if math.isnan(x) else f"{x:{fmt}}{unit}"
        print(f"{m.from_speed * 3.6:5.0f} -> {m.to_speed * 3.6:3.0f} km/h "
              f"{f(m.rise_time, ' s'):>8} {f(m.overshoot, ' %', '.1f'):>10} "
              f"{f(m.settling_time, ' s'):>9} {f(m.steady_error * 3.6, ' km/h'):>11}")
    return metrics


def save(samples: list[Sample], metrics: list[StepMetrics], out_dir: Path, label: str) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    name = f"step-{stamp}" + (f"-{label}" if label else "")
    csv_path = out_dir / f"{name}.csv"
    with csv_path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "set_speed_mps", "speed_mps", "throttle", "brake"])
        for s in samples:
            w.writerow([f"{s.t:.4f}", f"{s.set_speed:.2f}", f"{s.speed:.2f}",
                        f"{s.throttle:.3f}", f"{s.brake:.3f}"])

    import matplotlib
    matplotlib.use("Agg")  # no window: write a file
    import matplotlib.pyplot as plt

    t = [s.t for s in samples]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True,
                                   gridspec_kw={"height_ratios": [3, 1]})
    ax1.plot(t, [s.set_speed * 3.6 for s in samples], color="0.3", lw=1.2, ls="--",
             label="set speed")
    ax1.plot(t, [s.speed * 3.6 for s in samples], color="#ef8a24", lw=1.8, label="speed")
    ax1.set_ylabel("km/h")
    ax1.grid(alpha=0.3)
    ax1.legend(loc="upper right")
    title = "Cruise control step response" + (f" ({label})" if label else "")
    ax1.set_title(title)
    for m in metrics:
        if math.isnan(m.rise_time) and math.isnan(m.settling_time):
            continue
        txt = (f"rise {m.rise_time:.2f} s\nover {m.overshoot:.1f} %\n"
               f"settle {m.settling_time:.2f} s\nerr {m.steady_error * 3.6:.2f} km/h")
        ax1.annotate(txt.replace("nan", "--"), xy=(m.start, max(m.from_speed, m.to_speed) * 3.6),
                     xytext=(6, -4), textcoords="offset points", va="top", fontsize=8,
                     family="monospace", bbox={"boxstyle": "round", "fc": "white", "alpha": 0.8})
    ax2.plot(t, [s.throttle * 100 for s in samples], color="#4cbf59", lw=1.2, label="throttle")
    ax2.plot(t, [s.brake * 100 for s in samples], color="#e64d40", lw=1.2, label="brake")
    ax2.set_ylabel("%")
    ax2.set_ylim(-5, 105)
    ax2.set_xlabel("time [s]")
    ax2.grid(alpha=0.3)
    ax2.legend(loc="upper right")
    fig.tight_layout()
    png_path = out_dir / f"{name}.png"
    fig.savefig(png_path, dpi=110)
    print(f"\nWrote {csv_path}\n      {png_path}")


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=__doc__.split("\n", 1)[1])
    p.add_argument("--channel", default="vcan0")
    p.add_argument("--profile", default=DEFAULT_PROFILE,
                   help=f"set speeds as t[s]:v[m/s],... (default {DEFAULT_PROFILE})")
    p.add_argument("--duration", type=float, default=DEFAULT_DURATION,
                   help=f"seconds (default {DEFAULT_DURATION:g})")
    p.add_argument("--label", default="", help="added to the file names, e.g. kp0.3-ki0.1")
    p.add_argument("--out", type=Path, default=Path("build/step-test"))
    p.add_argument("--self-test", action="store_true", help="check the metrics code and exit")
    args = p.parse_args()

    if args.self_test:
        return self_test()
    profile = parse_profile(args.profile)
    samples, stats = run(args.channel, profile, args.duration)
    if not samples:
        print("step-test: no CHASSIS frames recorded", file=sys.stderr)
        return 1
    metrics = report(samples, stats, profile, args.duration)
    save(samples, metrics, args.out, args.label)
    return 0


if __name__ == "__main__":
    sys.exit(main())
