import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from replay_heading_trial import BASELINE, FIX, GAP, IMU_VALID, RESET, replay


def sample(tick, counts, yaw, flags=IMU_VALID):
    return {"tick": tick, "wheel_counts": counts, "imu_yaw_deg": yaw, "flags": flags}


def trial(records, **fields):
    return {"format": "heading-trial-v1", "state": 2, "stored": len(records),
            "start_tick": records[0]["tick"], "wheel_diameter_cm": 6,
            "counts_per_rev": 40810, "wheel_x_cm": 23.6, "wheel_y_cm": 8.8,
            "lateral_scale": 1.0349, "forward_scale": 1.028666,
            "missing_samples": 0, "dropped_records": 0, "records": records} | fields


class ReplayHeadingTrial(unittest.TestCase):
    def test_straight_push_shared_increments(self):
        values = [sample(100, [0]*4, 170, BASELINE|IMU_VALID),
                  sample(120, [400]*4, 170), sample(140, [400]*4, 170)]
        first, result = replay(trial(values), 0.5)
        for entry in result["trajectories"].values():
            self.assertTrue(entry["complete"])
            self.assertAlmostEqual(entry["endpoint"]["lateral_cm"], 0)
            self.assertAlmostEqual(entry["endpoint"]["forward_cm"], 800 * math.pi * 6 / 40810 * 1.028666)
            self.assertAlmostEqual(entry["endpoint"]["turn_deg"], 0)
        self.assertEqual(first[0]["encoder_x_cm"], 0)

    def test_clockwise_and_counterclockwise_wrap(self):
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                yaw0, yaw1 = (359, 1) if sign == 1 else (1, 359)
                ticks = [0xFFFFFFF8, 12] # Twenty milliseconds across HAL tick wrap.
                counts = [-1000*sign, 1000*sign, 1000*sign, -1000*sign]
                log = trial([sample(ticks[0], [0]*4, yaw0, BASELINE|IMU_VALID),
                             sample(ticks[1], counts, yaw1)])
                wheel = sign * math.degrees(4000 * math.pi * 6 / 40810 / (2*(23.6+8.8)))
                for weight in (0., 0.25, 1.):
                    rows, result = replay(log, weight)
                    self.assertEqual(rows[-1]["relative_ms"], 20)
                    for method, angle in (("encoder", wheel), ("imu", sign*2),
                                          ("fused", weight*sign*2 + (1-weight)*wheel)):
                        pose = result["trajectories"][method]["endpoint"]
                        self.assertAlmostEqual(pose["turn_deg"], angle)
                        self.assertEqual(pose["lateral_cm"], 0)
                        self.assertEqual(pose["forward_cm"], 0)

    def test_signed_wire_wrap_and_projection(self):
        records = [sample(100, [0]*4, 179, BASELINE | IMU_VALID),
                   sample(120, [0]*4, -179),
                   sample(140, [500]*4, -179)]
        rows, result = replay(trial(records), 0.5)
        forward = rows[-1]["forward_cm"]
        for name, yaw in (("encoder", 0), ("imu", 2), ("fused", 1)):
            endpoint = result["trajectories"][name]["endpoint"]
            self.assertAlmostEqual(endpoint["turn_deg"], yaw)
            self.assertAlmostEqual(endpoint["lateral_cm"], forward * math.sin(math.radians(yaw)))
            self.assertAlmostEqual(endpoint["forward_cm"], forward * math.cos(math.radians(yaw)))

    def test_events_and_missing_data(self):
        baseline = sample(100, [0]*4, 0, BASELINE|IMU_VALID)
        rows, summary = replay(trial([baseline, sample(110, [0]*4, None, FIX),
                                      sample(140, [100]*4, 1, IMU_VALID|GAP),
                                      sample(150, [0]*4, None, RESET),
                                      sample(160, [100]*4, 350)],
                                     missing_samples=1, dropped_records=3), 0.5)
        self.assertEqual(summary["missing_samples_estimate"], 1)
        self.assertEqual(summary["dropped_records"], 3)
        self.assertEqual(summary["timing_gap_intervals"], 1)
        self.assertEqual([event["event"] for event in summary["events"]], ["visual_fix", "pose_reset"])
        self.assertNotIn("imu_yaw_deg", rows[-1])
        self.assertEqual(summary["trajectories"]["encoder"]["endpoint"]["sample_tick"], 160)
        self.assertEqual(summary["trajectories"]["imu"]["endpoint"]["sample_tick"], 140)
        self.assertFalse(summary["trajectories"]["encoder"]["complete"])
        invalid = trial([baseline, sample(120, [100]*4, None, 0)])
        _, result = replay(invalid, 0.5)
        self.assertTrue(result["trajectories"]["encoder"]["complete"])
        self.assertFalse(result["trajectories"]["imu"]["complete"])


if __name__ == "__main__":
    unittest.main(verbosity=2)

