"""Replay the raw heading trial exported by the telemetry page."""
import argparse
import csv
import json
import math
from pathlib import Path

IMU_VALID, BASELINE, RESET, FIX, GAP, DELTA_LOST, POSE_CORRECTION = (1 << i for i in range(7))
EVENTS = {RESET: "pose_reset", FIX: "visual_fix", POSE_CORRECTION: "pose_correction"}
NAMES = ("encoder", "imu", "fused")


def replay(trial, imu_weight):
    if trial.get("format") != "heading-trial-v1" or trial["state"] != 2:
        raise ValueError("Expected a sealed heading-trial-v1 export")
    if not 0 <= imu_weight <= 1:
        raise ValueError("IMU weight must be between 0 and 1")
    samples = trial["records"]
    if len(samples) != trial["stored"]:
        raise ValueError("Download is incomplete: stored record count does not match")
    cm_per_count = math.pi * trial["wheel_diameter_cm"] / trial["counts_per_rev"]
    rotation_denominator = 2 * (trial["wheel_x_cm"] + trial["wheel_y_cm"])
    relative_tick = lambda record: (record["tick"] - trial["start_tick"]) & 0xFFFFFFFF
    states = {name: [0., 0., 0.] for name in NAMES}
    endpoints = {}
    broken = {}
    previous_imu = None
    baseline_seen = False
    rows, events = [], []
    for r in sorted(samples, key=relative_tick):
        flags = r["flags"]
        time_ms = relative_tick(r)
        if flags in EVENTS:
            event = {"tick": r["tick"], "relative_ms": time_ms, "event": EVENTS[flags]}
            events.append(event)
            rows.append(event)
            if flags == RESET and baseline_seen:
                broken.setdefault("imu", "IMU reference reset")
                if imu_weight:
                    broken.setdefault("fused", "IMU reference reset")
            continue
        wheel_counts = r["wheel_counts"]
        if len(wheel_counts) != 4:
            raise ValueError("Expected four signed wheel increments")
        d1, d2, d3, d4 = (count * cm_per_count for count in wheel_counts)
        right = (-d1+d2-d3+d4) / 4 * trial["lateral_scale"]
        forward = (d1+d2+d3+d4) / 4 * trial["forward_scale"]
        wheel_turn = (-d1+d2+d3-d4) / rotation_denominator
        imu = r["imu_yaw_deg"] if flags & IMU_VALID else None
        row = {"tick": r["tick"], "relative_ms": time_ms, "flags": flags,
               "right_cm": right, "forward_cm": forward}
        if flags & BASELINE:
            if baseline_seen:
                raise ValueError("Duplicate recording baseline")
            baseline_seen = True
            row["event"] = "baseline"
            wheel_turn = 0.
            imu_turn = 0. if imu is not None else None
        elif baseline_seen:
            imu_turn = (math.radians((imu - previous_imu + 180) % 360 - 180)
                        if imu is not None and previous_imu is not None else None)
        else:
            raise ValueError("Recording is missing the initial sample")
        previous_imu = imu

        if flags & DELTA_LOST:
            for name in NAMES:
                broken.setdefault(name, "encoder increment outside recording range")
            row["right_cm"] = row["forward_cm"] = None
        if imu_turn is None:
            broken.setdefault("imu", "IMU alignment unavailable")
            if imu_weight:
                broken.setdefault("fused", "IMU alignment unavailable")

        if not imu_weight:
            fused_turn = wheel_turn
        elif imu_turn is None:
            fused_turn = None
        else:
            fused_turn = imu_weight * imu_turn + (1 - imu_weight) * wheel_turn
        turns = (wheel_turn, imu_turn, fused_turn)
        for name, turn in zip(NAMES, turns):
            if name in broken:
                continue
            x, y, yaw = states[name]
            midpoint = yaw + turn / 2
            x += right * math.cos(midpoint) + forward * math.sin(midpoint)
            y += -right * math.sin(midpoint) + forward * math.cos(midpoint)
            yaw += turn
            states[name] = [x, y, yaw]
            row.update({f"{name}_x_cm": x, f"{name}_y_cm": y, f"{name}_yaw_deg": math.degrees(yaw)})
            endpoints[name] = {"lateral_cm": x, "forward_cm": y, "turn_deg": math.degrees(yaw),
                               "sample_tick": r["tick"], "relative_ms": time_ms}
        rows.append(row)

    summary = {"imu_weight": imu_weight, "stored_records": len(samples), "events": events,
               "missing_samples_estimate": trial["missing_samples"],
               "timing_gap_intervals": sum(bool(r["flags"] & GAP) for r in samples),
               "dropped_records": trial["dropped_records"], "trajectories": {}}
    for name in NAMES:
        summary["trajectories"][name] = {"endpoint": endpoints.get(name),
                                          "complete": bool(name in endpoints and name not in broken
                                                           and not trial["dropped_records"]
                                                           and not trial["missing_samples"]),
                                          "break_reason": broken.get(name)}
    return rows, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path, help="heading-trial-*.json exported by the telemetry page")
    parser.add_argument("--imu-weight", type=float, default=0.5,
                        help="IMU contribution to each fused heading increment (0–1)")
    parser.add_argument("--output", type=Path, help="output prefix, default: input path without extension")
    args = parser.parse_args()
    try:
        trial = json.loads(args.log.read_text(encoding="utf-8-sig"))
        rows, summary = replay(trial, args.imu_weight)
    except (OSError, ValueError, TypeError, KeyError, ZeroDivisionError) as error:
        parser.error(str(error))
    prefix = args.output or args.log.with_suffix("")
    fields = ["tick", "relative_ms", "event", "flags", "right_cm", "forward_cm"]
    fields += [f"{name}_{axis}" for name in NAMES for axis in ("x_cm", "y_cm", "yaw_deg")]
    csv_path = prefix.with_name(prefix.name + "-trajectories.csv")
    with csv_path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    json_path = prefix.with_name(prefix.name + "-summary.json")
    json_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(csv_path)
    print(json_path)


if __name__ == "__main__":
    main()

