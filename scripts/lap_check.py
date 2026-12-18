#!/usr/bin/env python3
"""Lap check for lane keeping: drive laps at set speeds, score how well the car keeps its lane.

The test rig plays the driver: it sends CRUISE_SET (0x300) at 10 Hz so the
powertrain ECU holds a speed, records LANE (0x210), LAP (0x220), CHASSIS
(0x200) and STEER_CMD (0x100) from the bus, and scores every full lap:

    lane error      LANE offset - right lane centre (-1.75 m); worst and rms
    out of lane     time with |lane error| > 0.85 m, i.e. a wheel on a lane line
    STEER_CMD gap   longest silence of the steering ECU; > 100 ms trips the
                    car's fail-safe (steering held)

PASS: every lap completed, worst lane error <= 0.85 m, no STEER_CMD gap > 100 ms.
It stops early (FAIL) if the car leaves the road, stops moving, or LANE stops.

Laps are counted from the start line, as in the sim's HUD: the few metres
before the first crossing are not scored. Several speeds (--speeds 8,12) run
--laps laps each, back to back; the speed changes at the start line, on the
long straight.

Writes a CSV of the run and a PNG (lane error and steering against the
distance along the lap) to build/lap-check/. Exit status 0 = PASS, 1 = FAIL.

Usually run through scripts/lap-check.sh, which starts the headless car and
the ECUs first. With --attach it scores a setup that's already running, e.g.
    terminal 1: scripts/up.sh -- --no-hmi      (the sim must not send CRUISE_SET itself)
    terminal 2: scripts/lap-check.sh --attach

Timestamps come from CLOCK_MONOTONIC on receipt, the same clock as the sim's
physics loop (kernel CAN timestamps use CLOCK_REALTIME).
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

# Must match common/can/car_can.h (CAR_CAN_ID_*, scaling, invalid markers).
ID_STEER_CMD = 0x100
ID_DRIVE_CMD = 0x101
ID_CHASSIS = 0x200
ID_LANE = 0x210
ID_LAP = 0x220
ID_CRUISE_SET = 0x300
CRUISE_PERIOD = 0.100  # s

# Must match the sim (core/lap_tracker.hpp, VehicleParams, the default track).
LANE_CENTRE = -1.75  # m, right lane centre: a quarter of the 7 m road
LANE_MARGIN = 0.85   # m, (3.5 m lane - 1.8 m car) / 2: a wheel touches the line
ROAD_HALF_WIDTH = 3.5  # m, past this the car's reference point is off the road
WHEELBASE = 2.6      # m, for the "road needs" steering angle atan(L * curvature)
STEER_TIMEOUT = 0.100  # s, the car's command timeout (core/command_guard.hpp)

DEFAULT_SPEEDS = "10"  # m/s (36 km/h)
DEFAULT_LAPS = 3


# --- Frames -------------------------------------------------------------------

def _u16(data: bytes, i: int) -> int:
    return data[i] | (data[i + 1] << 8)


def _signed(data: bytes, i: int, step: float) -> float:
    """int16 little-endian, 0x8000 = invalid marker -> NaN."""
    raw = _u16(data, i)
    if raw == 0x8000:
        return math.nan
    return (raw - 0x10000 if raw >= 0x8000 else raw) * step


def _unsigned(data: bytes, i: int, step: float) -> float:
    """uint16 little-endian, 0xFFFF = invalid marker -> NaN."""
    raw = _u16(data, i)
    return math.nan if raw == 0xFFFF else raw * step


def unpack_lane(data: bytes) -> tuple[float, float, float]:
    """LANE -> (lateral offset [m], heading error [rad], curvature [1/m])."""
    return _signed(data, 0, 0.001), _signed(data, 2, 0.0001), _signed(data, 4, 0.00001)


def unpack_chassis(data: bytes) -> tuple[float, float]:
    """CHASSIS -> (wheel speed [m/s], actual steering angle [rad])."""
    return _unsigned(data, 0, 0.01), _signed(data, 2, 0.0001)


def unpack_lap(data: bytes) -> float:
    return _unsigned(data, 0, 0.1)


def unpack_steer_cmd(data: bytes) -> float:
    return _signed(data, 0, 0.0001)


def pack_cruise_set(speed: float) -> bytes:
    raw = round(speed / 0.01)
    if not 0 <= raw <= 65534:
        raw = 0xFFFF
    return raw.to_bytes(2, "little")


# --- Laps ---------------------------------------------------------------------

class LapCounter:
    """Lap number from LAP distances: +1 each time the distance wraps from
    near the end of the lap to near 0 (a drop of more than DROP metres).
    0 until the first crossing, as in the sim's LapTracker."""

    DROP = 50.0  # m; between two LAP frames (100 ms) the car moves a few metres

    def __init__(self) -> None:
        self.lap = 0
        self.last: float | None = None
        self.length = math.nan  # m, one lap, known after the first full lap

    def update(self, distance: float) -> bool:
        """Returns True if this distance started a new lap."""
        if math.isnan(distance):
            return False
        crossed = self.last is not None and self.last - distance > self.DROP
        if crossed:
            if self.lap >= 1:
                self.length = self.last  # the last distance before the line, ~ the length
            self.lap += 1
        self.last = distance
        return crossed


@dataclass
class Sample:
    t: float               # s since the start of the run
    lap: int               # 0 = before the first crossing
    set_speed: float       # m/s, what the rig asked for
    distance: float        # m along the lap (LAP, carried forward with the speed between frames)
    speed: float           # m/s
    offset: float          # m from the centre line
    heading_error: float   # rad
    curvature: float       # 1/m
    steer_cmd: float       # rad, the latest STEER_CMD (NaN: none yet)
    steer_actual: float    # rad, from CHASSIS

    @property
    def lane_error(self) -> float:
        return self.offset - LANE_CENTRE


@dataclass
class LapResult:
    number: int
    set_speed: float       # m/s
    time: float            # s
    mean_speed: float      # m/s
    max_error: float       # m, worst |lane error|
    rms_error: float       # m
    out_of_lane: float     # s with |lane error| > LANE_MARGIN
    max_steer: float       # rad, largest |STEER_CMD|
    steer_gap: float       # s, longest gap between STEER_CMD frames (the whole lap if none)
    complete: bool         # False: the run stopped during this lap

    @property
    def passed(self) -> bool:
        return self.complete and self.max_error <= LANE_MARGIN and self.steer_gap <= STEER_TIMEOUT


def score_laps(samples: list[Sample], steer_times: list[float], completed: int) -> list[LapResult]:
    """One result per lap 1..; laps after `completed` (the run stopped during
    them) are scored but marked incomplete."""
    results = []
    last_lap = max((s.lap for s in samples), default=0)
    for n in range(1, last_lap + 1):
        lap = [s for s in samples if s.lap == n]
        if len(lap) < 2:
            continue
        t0, t1 = lap[0].t, lap[-1].t
        errors = [abs(s.lane_error) for s in lap if not math.isnan(s.lane_error)]
        dts = [b.t - a.t for a, b in zip(lap, lap[1:])]
        out = sum(dt for s, dt in zip(lap, dts) if abs(s.lane_error) > LANE_MARGIN)
        # STEER_CMD gaps inside the lap, counting from the lap's start and to its end.
        times = [t0] + [t for t in steer_times if t0 <= t <= t1] + [t1]
        steer = [abs(s.steer_cmd) for s in lap if not math.isnan(s.steer_cmd)]
        results.append(LapResult(
            number=n,
            set_speed=lap[-1].set_speed,  # the first sample may predate the change
            time=t1 - t0,
            mean_speed=sum(s.speed for s in lap) / len(lap),
            max_error=max(errors, default=math.nan),
            rms_error=math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else math.nan,
            out_of_lane=out,
            max_steer=max(steer, default=math.nan),
            steer_gap=max(b - a for a, b in zip(times, times[1:])),
            complete=n <= completed,
        ))
    return results


# --- Recording ------------------------------------------------------------------

@dataclass
class Run:
    samples: list[Sample] = field(default_factory=list)
    steer_times: list[float] = field(default_factory=list)
    stop_reason: str = ""  # empty: all laps driven
    completed: int = 0     # full laps: start line to start line
    track_length: float = math.nan


def preflight(bus) -> None:
    """One second of listening: is the car there, the powertrain ECU, the
    steering ECU, and nobody else playing the driver?"""
    seen: dict[int, int] = {}
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        msg = bus.recv(timeout=0.1)
        if msg is not None:
            seen[msg.arbitration_id] = seen.get(msg.arbitration_id, 0) + 1
    problems = []
    if not seen.get(ID_LANE):
        problems.append("no LANE frames: is the car running? (scripts/up.sh -- --no-hmi)")
    if not seen.get(ID_DRIVE_CMD):
        problems.append("no DRIVE_CMD frames: the powertrain ECU holds the speed, start it")
    if seen.get(ID_CRUISE_SET):
        problems.append("someone else sends CRUISE_SET: start the sim with --no-hmi")
    if problems:
        raise SystemExit("lap-check: " + "\n           ".join(problems))
    if not seen.get(ID_STEER_CMD):
        print("lap-check: no STEER_CMD yet: nobody steers, so expect the car to leave its lane")


def run(channel: str, speeds: list[float], laps: int) -> Run:
    import can  # python-can, from scripts/requirements.txt

    ids = (ID_STEER_CMD, ID_DRIVE_CMD, ID_CHASSIS, ID_LANE, ID_LAP, ID_CRUISE_SET)
    bus = can.Bus(interface="socketcan", channel=channel, receive_own_messages=False,
                  can_filters=[{"can_id": i, "can_mask": 0x7FF} for i in ids])
    out = Run()
    total_laps = laps * len(speeds)
    counter = LapCounter()
    speed = steer_actual = math.nan
    steer_cmd = math.nan
    distance, distance_at = math.nan, 0.0
    try:
        preflight(bus)
        print(f"Driving {laps} lap(s) at " + ", ".join(f"{v * 3.6:.0f} km/h" for v in speeds)
              + f"; pass = worst lane error <= {LANE_MARGIN} m on every lap")
        # Generous cap: a 440 m lap at the slowest speed, 1.5 times over, plus the start.
        cap = 60.0 + total_laps * 1.5 * 450.0 / min(speeds)
        t0 = time.monotonic()
        next_send = t0
        last_lane = t0
        moving_at = t0
        off_road_at: float | None = None
        set_speed = speeds[0]
        while True:
            now = time.monotonic()
            t = now - t0
            if counter.lap > total_laps:
                break
            if t > cap:
                out.stop_reason = f"took longer than {cap:.0f} s"
                break
            if now - last_lane > 0.5:
                out.stop_reason = "LANE frames stopped: did the car exit?"
                break
            if t > 10.0 and now - moving_at > 10.0:
                out.stop_reason = f"the car stood still for 10 s (lap {counter.lap})"
                break
            if off_road_at is not None and now - off_road_at > 1.0:
                out.stop_reason = (f"left the road on lap {counter.lap}, "
                                   f"{distance:.0f} m after the start line")
                break

            if now >= next_send:
                lap_index = max(counter.lap, 1) - 1
                set_speed = speeds[min(lap_index // laps, len(speeds) - 1)]
                bus.send(can.Message(arbitration_id=ID_CRUISE_SET, is_extended_id=False,
                                     data=pack_cruise_set(set_speed)))
                next_send += CRUISE_PERIOD
            msg = bus.recv(timeout=max(0.0, min(next_send - time.monotonic(), 0.1)))
            if msg is None:
                continue
            now = time.monotonic()
            t = now - t0
            mid, data = msg.arbitration_id, bytes(msg.data)
            if mid == ID_STEER_CMD and len(data) >= 2:
                steer_cmd = unpack_steer_cmd(data)
                out.steer_times.append(t)
            elif mid == ID_CHASSIS and len(data) >= 4:
                speed, steer_actual = unpack_chassis(data)
                if speed > 0.5:
                    moving_at = now
            elif mid == ID_LAP and len(data) >= 2:
                distance, distance_at = unpack_lap(data), t
                if counter.update(distance):
                    if counter.lap > 1:
                        done = counter.lap - 1
                        print(f"  lap {done} done ({t:.0f} s)")
            elif mid == ID_LANE and len(data) >= 6:
                last_lane = now
                offset, heading, curvature = unpack_lane(data)
                if abs(offset) > ROAD_HALF_WIDTH or math.isnan(offset):
                    off_road_at = off_road_at or now
                # LAP comes at 10 Hz; carry the distance forward to this LANE frame.
                d = distance + (0.0 if math.isnan(speed) else speed * (t - distance_at))
                out.samples.append(Sample(t, counter.lap, set_speed, d, speed, offset, heading,
                                          curvature, steer_cmd, steer_actual))
            elif mid == ID_CRUISE_SET:
                raise SystemExit("lap-check: someone else sends CRUISE_SET (start the sim with --no-hmi)")
    except KeyboardInterrupt:
        out.stop_reason = "interrupted (Ctrl+C)"
    finally:
        try:
            # Ask for standstill so the car doesn't keep going after the check.
            for _ in range(3):
                bus.send(can.Message(arbitration_id=ID_CRUISE_SET, is_extended_id=False,
                                     data=pack_cruise_set(0.0)))
        finally:
            bus.shutdown()
    out.track_length = counter.length
    out.completed = max(counter.lap - 1, 0)
    return out


# --- Report ---------------------------------------------------------------------

def _deg(rad: float) -> str:
    return "--" if math.isnan(rad) else f"{math.degrees(rad):.1f} deg"


def report(run_: Run, results: list[LapResult], laps_wanted: int) -> bool:
    full = [r for r in results if r.complete]
    passed = (not run_.stop_reason and len(full) >= laps_wanted
              and all(r.passed for r in full))

    print(f"\n{'lap':>3} {'set':>8} {'time':>8} {'worst':>8} {'rms':>7} {'out of lane':>12}"
          f" {'max steer':>10} {'STEER gap':>10}")
    for r in results:
        flag = "" if r.complete else "  (stopped)"
        bad = " <" if r.complete and not r.passed else ""
        print(f"{r.number:>3} {r.set_speed * 3.6:5.0f} km/h {r.time:6.1f} s {r.max_error:6.2f} m"
              f" {r.rms_error:5.2f} m {r.out_of_lane:10.1f} s {_deg(r.max_steer):>12}"
              f" {r.steer_gap * 1000:7.0f} ms{bad}{flag}")
    if not math.isnan(run_.track_length):
        print(f"\nTrack length from LAP: {run_.track_length:.0f} m")
    if run_.stop_reason:
        print(f"Stopped early: {run_.stop_reason}")
    print("\n" + ("PASS" if passed else "FAIL")
          + f": {len(full)}/{laps_wanted} full laps, lane margin {LANE_MARGIN} m")
    return passed


def save(run_: Run, results: list[LapResult], passed: bool, out_dir: Path, label: str) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    name = f"lap-{stamp}" + (f"-{label}" if label else "")
    csv_path = out_dir / f"{name}.csv"
    with csv_path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "lap", "set_speed_mps", "distance_m", "speed_mps", "offset_m",
                    "lane_error_m", "heading_error_rad", "curvature_1pm", "steer_cmd_rad",
                    "steer_actual_rad"])
        for s in run_.samples:
            w.writerow([f"{s.t:.4f}", s.lap, f"{s.set_speed:.2f}", f"{s.distance:.2f}",
                        f"{s.speed:.2f}", f"{s.offset:.3f}", f"{s.lane_error:.3f}",
                        f"{s.heading_error:.4f}", f"{s.curvature:.5f}", f"{s.steer_cmd:.4f}",
                        f"{s.steer_actual:.4f}"])

    import matplotlib
    matplotlib.use("Agg")  # no window: write a file
    import matplotlib.pyplot as plt

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(11, 8), sharex=True,
                                        gridspec_kw={"height_ratios": [2, 2, 1]})
    colours = plt.get_cmap("tab10")
    laps = sorted({s.lap for s in run_.samples if s.lap >= 1})
    for i, n in enumerate(laps):
        lap = [s for s in run_.samples if s.lap == n]
        d = [s.distance for s in lap]
        c = colours(i % 10)
        tag = f"lap {n}, {lap[-1].set_speed * 3.6:.0f} km/h"
        ax1.plot(d, [s.lane_error for s in lap], color=c, lw=1.4, label=tag)
        ax2.plot(d, [math.degrees(s.steer_cmd) for s in lap], color=c, lw=1.4)
        ax2.plot(d, [math.degrees(s.steer_actual) for s in lap], color=c, lw=0.8, ls=":")
        ax3.plot(d, [math.degrees(s.heading_error) for s in lap], color=c, lw=1.0)
        if i == 0:
            road = [math.degrees(math.atan(WHEELBASE * s.curvature)) for s in lap]
            ax2.plot(d, road, color="0.2", lw=1.0, ls="--", label="road: atan(L curvature)")
    for y in (LANE_MARGIN, -LANE_MARGIN):
        ax1.axhline(y, color="#e64d40", lw=1.0, ls="--")
    ax1.axhline(0.0, color="0.5", lw=0.8)
    ax1.set_ylabel("lane error [m]\n(+ left of lane centre)")
    ax1.set_ylim(-1.5, 1.5)
    verdict = "PASS" if passed else "FAIL"
    worst = max((r.max_error for r in results), default=math.nan)
    ax1.set_title(f"Lap check: {verdict}, worst lane error {worst:.2f} m"
                  + (f" ({label})" if label else "")
                  + (f"\nstopped early: {run_.stop_reason}" if run_.stop_reason else ""))
    if laps:
        ax1.legend(loc="upper right", fontsize=8)
    ax2.set_ylabel("steering [deg]\nsolid: STEER_CMD, dotted: actual")
    if laps:
        ax2.legend(loc="upper right", fontsize=8)
    ax3.set_ylabel("heading error\n[deg]")
    ax3.set_xlabel("distance along the lap [m]")
    for ax in (ax1, ax2, ax3):
        ax.grid(alpha=0.3)
    fig.tight_layout()
    png_path = out_dir / f"{name}.png"
    fig.savefig(png_path, dpi=110)
    plt.close(fig)
    print(f"\nWrote {csv_path}\n      {png_path}")


# --- Self-test ----------------------------------------------------------------

def self_test() -> int:
    failures = 0

    def check(name: str, ok: bool, detail: str) -> None:
        nonlocal failures
        print(("[PASS] " if ok else "[FAIL] ") + f"{name}: {detail}")
        failures += not ok

    # The exact bytes from sim/tests/car_can_test.cpp.
    off, head, curv = unpack_lane(bytes([0x2A, 0xF9, 0x7B, 0x00, 0x8D, 0x20]))
    check("LANE bytes decode like car_can.c", abs(off + 1.75) < 1e-9 and abs(head - 0.0123) < 1e-9
          and abs(curv - 0.08333) < 1e-9, f"{off:.3f} m, {head:.4f} rad, {curv:.5f} 1/m")
    check("invalid marker -> NaN", math.isnan(unpack_lane(bytes([0, 0x80, 0, 0, 0, 0]))[0]),
          "0x8000 offset")

    counter = LapCounter()
    crossings = [counter.update(d) for d in (436.0, 438.5, 0.6, 3.0, 300.0, 439.0, 1.0, math.nan)]
    check("laps count at the start line only", crossings == [False, False, True, False, False,
                                                              False, True, False]
          and counter.lap == 2 and counter.length == 439.0,
          f"crossings {crossings}, lap {counter.lap}, length {counter.length}")

    # Two laps of 10 s at 50 Hz: lap 1 sits 0.3 m left of the lane centre,
    # lap 2 drifts 1.0 m right for 2 s; STEER_CMD every 20 ms with one 0.3 s gap.
    samples, steer_times = [], []
    for k in range(1001):
        t = k * 0.02
        lap = 1 if t < 10.0 else 2
        err = 0.3 if lap == 1 else (-1.0 if 14.0 <= t < 16.0 else 0.0)
        samples.append(Sample(t, lap, 10.0, (t % 10.0) * 10.0, 10.0, LANE_CENTRE + err,
                              0.0, 0.0, 0.01, 0.01))
        if not 5.0 < t < 5.3:
            steer_times.append(t)
    r = score_laps(samples, steer_times, completed=2)
    check("two complete laps scored", len(r) == 2 and r[0].complete and r[1].complete,
          f"{len(r)} laps, complete {[x.complete for x in r]}")
    if len(r) == 2:
        check("worst/rms lane error, lap 1", abs(r[0].max_error - 0.3) < 1e-9
              and abs(r[0].rms_error - 0.3) < 1e-9, f"{r[0].max_error:.3f}, {r[0].rms_error:.3f} m")
        check("STEER_CMD gap found, lap 1 fails on it", abs(r[0].steer_gap - 0.30) < 0.011
              and not r[0].passed, f"gap {r[0].steer_gap * 1000:.0f} ms, passed {r[0].passed}")
        check("time out of lane, lap 2 fails on it", abs(r[1].out_of_lane - 2.0) < 0.05
              and abs(r[1].max_error - 1.0) < 1e-9 and not r[1].passed,
              f"{r[1].out_of_lane:.2f} s out, worst {r[1].max_error:.2f} m")

    print("\nAll checks passed" if failures == 0 else f"\n{failures} check(s) failed")
    return 0 if failures == 0 else 1


# --- Main -------------------------------------------------------------------------

def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=__doc__.split("\n", 1)[1])
    p.add_argument("--channel", default="vcan0")
    p.add_argument("--speeds", default=DEFAULT_SPEEDS,
                   help=f"set speeds in m/s, comma-separated (default {DEFAULT_SPEEDS})")
    p.add_argument("--laps", type=int, default=DEFAULT_LAPS,
                   help=f"laps per speed (default {DEFAULT_LAPS})")
    p.add_argument("--label", default="", help="added to the file names, e.g. ky0.3-kpsi1.0")
    p.add_argument("--out", type=Path, default=Path("build/lap-check"))
    p.add_argument("--self-test", action="store_true", help="check the scoring code and exit")
    args = p.parse_args()

    if args.self_test:
        return self_test()
    speeds = [float(v) for v in args.speeds.split(",")]
    if args.laps < 1 or any(v <= 0 for v in speeds):
        p.error("--laps must be >= 1 and every speed > 0")

    result = run(args.channel, speeds, args.laps)
    if not result.samples:
        print("lap-check: no LANE frames recorded", file=sys.stderr)
        return 1
    laps_wanted = args.laps * len(speeds)
    results = score_laps(result.samples, result.steer_times, result.completed)
    passed = report(result, results, laps_wanted)
    save(result, results, passed, args.out, args.label)
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
