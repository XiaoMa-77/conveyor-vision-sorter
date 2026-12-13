"""Offline boundary tests for the reserved vision adapters.

No real camera, model weights, numpy, cv2 or network is used: the heavy
modules are injected as fakes only for the duration of a test.
"""

import base64
from contextlib import contextmanager
import sys
import types
import unittest
from unittest.mock import Mock, patch

from sorting.devices import DeviceError
from sorting.vision import FruitDetector, HTTPImageSource, Projector


@contextmanager
def fake_cv2_and_numpy(depth_ndim=2, decoded_image=None):
    """Minimal stand-ins; vision.py imports these lazily inside its methods."""
    fake_np = types.ModuleType("numpy")
    fake_np.uint8 = "uint8"
    fake_np.float32 = "float32"
    fake_np.frombuffer = Mock(return_value=b"encoded")
    fake_np.asarray = Mock(return_value=types.SimpleNamespace(ndim=depth_ndim))
    fake_cv2 = types.ModuleType("cv2")
    fake_cv2.IMREAD_COLOR = 1
    fake_cv2.imdecode = Mock(return_value=(object() if decoded_image is None
                                           else decoded_image))
    with patch.dict(sys.modules, {"numpy": fake_np, "cv2": fake_cv2}):
        yield fake_np, fake_cv2


def image_payload(available=True, stamp=100.0, encoded=b"x"):
    return {"available": available, "last_timestamp": stamp,
            "base64_data": base64.b64encode(encoded).decode()}


def frame_data(color_stamp=100.0, depth_stamp=100.0, server_stamp=100.0):
    return {"timestamp": server_stamp,
            "images": {"color": image_payload(True, color_stamp),
                       "depth": {"available": True, "last_timestamp": depth_stamp,
                                 "data": [0.5, 0.6]}}}


class FruitDetectorTests(unittest.TestCase):
    def test_missing_weight_file_is_rejected_before_importing_ultralytics(self):
        with self.assertRaises(FileNotFoundError):
            FruitDetector("models/definitely-not-present.pt")

    def test_labels_are_normalized_and_pixel_centers_computed(self):
        def box(cls_id, conf, xyxy):
            return types.SimpleNamespace(
                cls=types.SimpleNamespace(item=lambda: cls_id),
                conf=types.SimpleNamespace(item=lambda: conf),
                xyxy=[types.SimpleNamespace(tolist=lambda: xyxy)])

        result = types.SimpleNamespace(
            boxes=[box(0, 0.91, [10.0, 20.0, 30.0, 40.0]),
                   box(1, 0.88, [50.0, 60.0, 70.0, 80.0]),
                   box(2, 0.99, [1.0, 2.0, 3.0, 4.0])],
            names={0: "Apple", 1: "orange", 2: "person"})
        detector = object.__new__(FruitDetector)
        detector.model = types.SimpleNamespace(
            predict=lambda *_args, **_kwargs: [result])

        detections = detector.detect_pixels(types.SimpleNamespace(color=object()))

        self.assertEqual([item["label"] for item in detections],
                         ["apple", "orange", "other"])
        self.assertEqual(detections[0]["u"], 20.0)
        self.assertEqual(detections[0]["v"], 30.0)
        self.assertAlmostEqual(detections[0]["confidence"], 0.91)
        self.assertEqual(detections[0]["bbox"], [10.0, 20.0, 30.0, 40.0])


class ImageSourceTests(unittest.TestCase):
    def read_with(self, data, stamps=(100.0, 100.0), source=None):
        source = source or HTTPImageSource(Mock(request=Mock(return_value=data)))
        with fake_cv2_and_numpy(), \
             patch("sorting.vision.time.monotonic", side_effect=list(stamps)):
            return source.read()

    def test_unavailable_rgb_or_depth_pair_is_rejected(self):
        data = frame_data()
        data["images"]["depth"]["available"] = False
        with self.assertRaisesRegex(DeviceError, "paired RGB-D unavailable"):
            self.read_with(data)

    def test_timestamp_skew_between_color_and_depth_is_rejected(self):
        with self.assertRaisesRegex(DeviceError, "too far apart"):
            self.read_with(frame_data(color_stamp=100.0, depth_stamp=99.0))

    def test_nan_and_future_timestamps_fail_closed(self):
        for ts in (float("nan"), float("inf"), 100.025):
            with self.subTest(ts=ts), self.assertRaises(DeviceError):
                self.read_with(frame_data(color_stamp=ts, depth_stamp=100, server_stamp=100))

    def test_stale_frame_is_rejected(self):
        with self.assertRaisesRegex(DeviceError, "stale RGB-D"):
            self.read_with(frame_data(color_stamp=99.0, depth_stamp=99.0,
                                      server_stamp=100.0))

    def test_server_clock_ahead_of_sensor_clock_is_rejected(self):
        with self.assertRaisesRegex(DeviceError, "incompatible source clock"):
            self.read_with(frame_data(color_stamp=100.5, depth_stamp=100.5,
                                      server_stamp=100.0))

    def test_new_color_does_not_reuse_old_depth(self):
        data = frame_data()
        source = HTTPImageSource(Mock(request=Mock(return_value=data)))
        self.assertIsNotNone(self.read_with(data, source=source))
        data["images"]["color"]["last_timestamp"] += .005
        self.assertIsNone(self.read_with(data, source=source))

    def test_depth_unit_is_explicit(self):
        with self.assertRaises(ValueError):
            HTTPImageSource(Mock(), depth_unit=None)
        with fake_cv2_and_numpy() as (fake_np, _):
            source = HTTPImageSource(Mock(request=Mock(return_value=frame_data())),depth_unit="mm")
            depth = fake_np.asarray.return_value = Mock(ndim=2)
            depth.__imul__ = Mock(return_value=depth)
            source.read()
            depth.__imul__.assert_called_once_with(.001)

    def test_invalid_payload_is_rejected(self):
        with fake_cv2_and_numpy(depth_ndim=1), \
             patch("sorting.vision.time.monotonic", side_effect=[100.0, 100.0]):
            source = HTTPImageSource(Mock(request=Mock(
                return_value=frame_data())))
            with self.assertRaisesRegex(DeviceError, "invalid RGB-D payload"):
                source.read()

    def test_valid_frame_is_returned_and_repeated_stamp_is_skipped(self):
        source = HTTPImageSource(Mock(request=Mock(return_value=frame_data())))
        with fake_cv2_and_numpy(), \
             patch("sorting.vision.time.monotonic",
                   side_effect=[100.0, 100.0, 101.0, 101.0]):
            frame = source.read()
            again = source.read()

        self.assertIsNotNone(frame)
        self.assertEqual(frame.source_stamp, 100.0)
        self.assertLessEqual(frame.stamp, 100.0)
        self.assertIsNone(again, "same camera stamp must not be delivered twice")


class ProjectorTests(unittest.TestCase):
    def test_unverified_rgb_depth_registration_is_rejected(self):
        identity = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        rigid = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
        # numpy is imported before the registration gate; a stub is enough.
        with patch.dict(sys.modules, {"numpy": types.ModuleType("numpy")}):
            with self.assertRaisesRegex(ValueError, "registration"):
                Projector(identity, rigid, registered=False)


if __name__ == "__main__":
    unittest.main()
