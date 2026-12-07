"""双视的类别筛选、密集帧和 RV4 边界。"""
import unittest

import numpy as np

from rescue_vision.board_detector import decode_existing_output
from rescue_vision.dashboard import camera_class_ids
from rescue_vision.simple_protocol import decode, encode, observations_from_snapshot


# Deliberately shuffled: the class ID must come from the loaded model metadata.
NAMES = ["gripper_closed", "casualty", "blue_material_zone", "normal_material", "gripper",
         "red_material_zone", "hazard", "blue_casualty_zone", "core_material", "red_casualty_zone"]
BLOCKS = {"casualty", "normal_material", "hazard", "core_material"}
ZONES = {name for name in NAMES if name.endswith("_zone")}


class CameraDetectionTests(unittest.TestCase):
    def test_dense_frame_keeps_every_allowed_detection(self):
        output = np.zeros((1, 4 + len(NAMES), 8400), dtype=np.float32)
        # 80 distinct predictions for each label, all disjoint even within a class.
        for i in range(800):
            output[0, :4, i] = (8 + i % 40 * 15, 8 + i // 40 * 15, 8, 8)
            output[0, 4 + i % len(NAMES), i] = .9
        # A gripper must not become a block when its own winning class is excluded.
        output[0, 4 + NAMES.index("casualty"), 0] = .8
        cameras = {}
        for role, expected in (("upper", BLOCKS | ZONES), ("lower", BLOCKS)):
            ids = camera_class_ids(dict(enumerate(NAMES)) if role == "upper" else NAMES, role)
            self.assertEqual(set(ids), expected)
            boxes, labels, _ = decode_existing_output([output], len(NAMES), .35, .45, list(ids.values()))
            self.assertEqual(len(boxes), 80 * len(expected))
            self.assertEqual({NAMES[i] for i in labels}, expected)
            cameras[role] = dict(status="OK", age_ms=10, sequence=1,
                                 detections=[dict(name=NAMES[i]) for i in labels])
        # Converting the snapshot to RV4 overflow must not truncate its vision results.
        for obs in observations_from_snapshot(dict(cameras=cameras)):
            packet = decode(encode(obs, version=4))
            self.assertEqual((packet.status, packet.objects), ("overflow", ()))
        self.assertEqual([len(camera["detections"]) for camera in cameras.values()], [640, 320])


if __name__ == "__main__":
    unittest.main()
