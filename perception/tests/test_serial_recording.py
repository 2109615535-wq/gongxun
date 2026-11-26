"""Verify that the dashboard downloads the exact completed UART writes."""

from contextlib import closing, ExitStack
from http.client import HTTPConnection
import json
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from rescue_vision.dashboard import ControllerLink, make_server
from rescue_vision.serial_recording import SerialRecorder
from rescue_vision.simple_protocol import decode


class State:
    def __init__(self):
        self.lock = threading.RLock()
        self.cameras = {}
        self.link = dict(status="DISCONNECTED", protocol=None)
        self.controller = {}

    def snapshot(self):
        with self.lock:
            return dict(cameras=self.cameras, link=self.link.copy())


class FakePort:
    def __init__(self, link, *, lower_error=None):
        self.link = link
        self.lower_error = lower_error
        self.write_attempts = []
        self.complete_writes = []

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        pass

    def write(self, packet):
        self.write_attempts.append(packet)
        if len(self.write_attempts) == 2:
            self.link.stop.set()
            if isinstance(self.lower_error, OSError):
                raise self.lower_error
            if self.lower_error == "short":
                return len(packet) - 1
        self.complete_writes.append(packet)
        return len(packet)


class SerialRecordingTests(unittest.TestCase):
    def setUp(self):
        resources = ExitStack()
        self.addCleanup(resources.close)
        recorder = resources.enter_context(SerialRecorder())
        self.state = State()
        self.link = ControllerLink(self.state, "unused", "vision_simple_v4", serial_recorder=recorder)
        self.server = make_server(self.state, "127.0.0.1", 0, serial_recorder=recorder)
        self.thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": .01}, daemon=True)
        self.thread.start()
        self.addCleanup(self.close_server)

    def close_server(self):
        self.server.stop.set()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)

    def request(self, method, path, data=None, *, read_body=True):
        body = json.dumps(data).encode("utf-8") if data is not None else None
        headers = {"Connection": "close"}
        if body is not None:
            headers["Content-Type"] = "application/json"
        with closing(HTTPConnection("127.0.0.1", self.server.server_port, timeout=2)) as connection:
            connection.request(method, path, body=body, headers=headers)
            with connection.getresponse() as response:
                return response.status, response.read() if read_body else None

    def status(self):
        code, body = self.request("GET", "/api/status")
        self.assertEqual(code, 200, body)
        return json.loads(body)

    def set_recording(self, recording):
        code, body = self.request("POST", "/api/serial-recording", {"recording": recording})
        self.assertEqual(code, 200, body)
        status = json.loads(body)
        self.assertIs(status["recording"], recording)
        return status

    def send_round(self, frame_id, *, upper=None, lower=None, lower_error=None):
        self.state.cameras = {
            role: dict(status="OK", age_ms=10, sequence=frame_id, detections=[])
            for role in ("upper", "lower")
        }
        self.state.cameras["upper"].update(upper or {})
        self.state.cameras["lower"].update(lower or {})
        self.link.stop.clear()
        port = FakePort(self.link, lower_error=lower_error)
        serial = SimpleNamespace(Serial=lambda *_args, **_kwargs: port)
        with patch.dict(sys.modules, serial=serial), patch("rescue_vision.dashboard.time.monotonic", return_value=0.):
            self.link.run()
        self.assertEqual(len(port.write_attempts), 2)
        return port

    def test_download_preserves_exact_packet_bytes_order_and_recording_window(self):
        before = self.send_round(101).complete_writes
        self.assertEqual(self.set_recording(True)["frames"], 0)

        point = dict(x_right=-300., y_forward=400., ground_range=500.)
        rows = [
            dict(name="normal_material", position_mm=point, position_valid=True),
            dict(name="casualty"),
            dict(name="hazard", display_position_mm=point, position_valid=False),
            dict(name="core_material", position_mm=dict(point, x_right=None)),
            dict(name="red_material_zone", position_mm=point, position_valid=True),
            dict(name="blue_material_zone"),
        ]
        first = self.send_round(102, upper=dict(age_ms=235, detections=rows),
                                lower=dict(detections=[rows[0]]))
        second = self.send_round(103, upper=dict(age_ms=300), lower=dict(status="DISABLED"))
        third = self.send_round(104)
        written_packets = first.complete_writes + second.complete_writes + third.complete_writes

        current = self.status()["serial_recording"]
        self.assertTrue(current["recording"])
        self.assertEqual((current["frames"], current["write_errors"]), (6, 0))
        self.assertIsNone(current["download_url"])

        done = self.set_recording(False)
        self.assertEqual(done["frames"], 6)
        self.assertRegex(done["filename"], r"^视觉发往主控_\d{8}_\d{6}\.txt$")
        after = self.send_round(105).complete_writes

        # A caller that abandons its first download can retrieve the same file again.
        self.assertEqual(self.request("GET", done["download_url"], read_body=False)[0], 200)
        code, downloaded = self.request("GET", done["download_url"])
        self.assertEqual(code, 200)
        self.assertEqual(downloaded, b"".join(written_packets))
        self.assertEqual(self.request("GET", done["download_url"]), (200, downloaded))
        self.assertEqual(self.status()["serial_recording"], done)
        self.assertTrue(all(packet not in downloaded for packet in before + after))
        packets = downloaded.splitlines(keepends=True)
        self.assertTrue(all(packet.startswith(b"RV4,") and packet.endswith(b"\n") for packet in packets))
        self.assertEqual(len(packets), done["frames"])
        observations = [decode(packet) for packet in packets]
        self.assertEqual([(obs.source, obs.status) for obs in observations],
                         [("upper", "ok"), ("lower", "ok"), ("upper", "stale"),
                          ("lower", "fault"), ("upper", "empty"), ("lower", "empty")])
        mixed = observations[0]
        self.assertEqual(mixed.age_ms, 235)
        self.assertEqual([(obj.kind, int(obj.distance_valid)) for obj in mixed.objects],
                         [("green", 1), ("orange", 0), ("blue", 1), ("black", 0),
                          ("red_material_zone", 1), ("blue_material_zone", 0)])

    def test_short_write_and_exception_are_counted_and_excluded(self):
        self.send_round(200)
        self.set_recording(True)

        recorded = []
        rejected = []
        for count, error in enumerate(("short", OSError("serial disconnected")), start=1):
            with self.subTest(error=error):
                port = self.send_round(200 + count, lower_error=error)
                recorded.extend(port.complete_writes)
                rejected.append(port.write_attempts[-1])
                status = self.status()
                self.assertEqual(status["link"]["status"], "ERROR")
                recording = status["serial_recording"]
                self.assertTrue(recording["recording"])
                self.assertEqual((recording["frames"], recording["write_errors"]), (count, count))
                self.assertEqual((recording["short_writes"], recording["write_exceptions"]), (1, count - 1))

        done = self.set_recording(False)
        self.assertEqual((done["frames"], done["write_errors"]), (2, 2))
        code, downloaded = self.request("GET", done["download_url"])
        self.assertEqual(code, 200)
        self.assertEqual(downloaded, b"".join(recorded))
        self.assertTrue(all(packet not in downloaded for packet in rejected))


if __name__ == "__main__":
    unittest.main()
