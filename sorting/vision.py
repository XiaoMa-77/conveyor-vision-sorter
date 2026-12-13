"""Real RGB/depth inference through the supplied Python HTTP image service.

This is a compatibility image source; the production path should subscribe to
time-synchronized ROS RGB-D in memory to eliminate disk/base64 latency.
"""

import argparse
import base64
import math
from dataclasses import dataclass
import time

from .devices import DeviceError, RobotHTTP, load_config
from .tracking import Detection


@dataclass(frozen=True)
class RGBDFrame:
    color: object
    depth_m: object
    stamp: float
    source_stamp: float


class HTTPImageSource:
    def __init__(self, robot: RobotHTTP, *, max_age: float = 0.15,
                 max_skew: float = 0.03, depth_unit: str = "m"):
        if depth_unit not in ("m", "mm"):
            raise ValueError("depth unit must be m or mm")
        self.depth_unit = depth_unit
        if not (math.isfinite(max_age) and max_age > 0 and math.isfinite(max_skew) and max_skew >= 0):
            raise ValueError("invalid RGB-D timing limits")
        self.robot, self.max_age, self.max_skew = robot, max_age, max_skew
        self.last_stamp = self.last_depth_stamp = -1.0

    def read(self) -> RGBDFrame | None:
        import cv2
        import numpy as np
        before = time.monotonic()
        data = self.robot.request("/ros/image/get?include_color=true&include_depth=true")
        after = time.monotonic()
        color, depth = data["images"]["color"], data["images"]["depth"]
        if color.get("available") is not True or depth.get("available") is not True:
            raise DeviceError("paired RGB-D unavailable")
        cs, ds = color["last_timestamp"], depth["last_timestamp"]
        if not all(type(v) in (int, float) and math.isfinite(v)
                   for v in (cs, ds, data["timestamp"])):
            raise DeviceError("invalid RGB-D timestamps")
        if cs <= self.last_stamp or ds <= self.last_depth_stamp:
            return None
        if abs(cs - ds) > self.max_skew:
            raise DeviceError("RGB/depth timestamps too far apart")
        # Service response timestamp and ROS stamp must use the same wall clock.
        # /use_sim_time or camera device time requires an explicit clock mapping.
        server_age = data["timestamp"] - min(cs, ds)
        upper_age = server_age + (after - before)
        if data["timestamp"] - max(cs, ds) < -0.01 or upper_age > self.max_age:
            raise DeviceError("stale RGB-D or incompatible source clock")
        image = cv2.imdecode(np.frombuffer(base64.b64decode(color["base64_data"]),
                                          dtype=np.uint8), cv2.IMREAD_COLOR)
        depth_m = np.asarray(depth["data"], dtype=np.float32)
        if image is None or depth_m.ndim != 2:
            raise DeviceError("invalid RGB-D payload")
        if self.depth_unit == "mm":
            depth_m *= 0.001
        self.last_stamp, self.last_depth_stamp = cs, ds
        # Conservative local capture time: account for the full request roundtrip.
        return RGBDFrame(image, depth_m, after - max(0.0, upper_age), cs)


class FruitDetector:
    def __init__(self, weights: str):
        from pathlib import Path
        if not Path(weights).is_file():
            raise FileNotFoundError(f"provide trained fruit model: {weights}")
        from ultralytics import YOLO
        self.model = YOLO(weights)

    def detect_pixels(self, frame: RGBDFrame) -> list[dict]:
        result = self.model.predict(frame.color, conf=0.7, verbose=False)[0]
        detections = []
        for box in result.boxes:
            name = str(result.names[int(box.cls.item())]).lower()
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            detections.append({"label": name if name in ("apple", "orange") else "other",
                               "u": (x1 + x2) / 2, "v": (y1 + y2) / 2,
                               "confidence": float(box.conf.item()),
                               "bbox": [x1, y1, x2, y2]})
        return detections


class Projector:
    """Fixed camera only. A moving wrist camera needs a transform at capture time.

    Intrinsics operate in pixels; incoming depth is meters; T translation is mm.
    The result is a visible surface point, NOT a calibrated TCP grasp pose.
    """

    def __init__(self, camera_matrix, T_base_camera, *, registered: bool):
        import numpy as np
        if registered is not True:
            raise ValueError("RGB/depth registration must be verified")
        self.K = np.array(camera_matrix, dtype=float, copy=True)
        self.T = np.array(T_base_camera, dtype=float, copy=True)
        if (self.K.shape != (3, 3) or self.T.shape != (4, 4)
                or not np.isfinite(self.K).all() or not np.isfinite(self.T).all()
                or self.K[0, 0] <= 0 or self.K[1, 1] <= 0
                or not np.allclose(self.K[2], [0, 0, 1])
                or not np.allclose([self.K[0, 1], self.K[1, 0]], [0, 0])
                or not np.allclose(self.T[3], [0, 0, 0, 1])):
            raise ValueError("invalid camera matrix or rigid transform")
        if not (np.allclose(self.T[:3, :3].T @ self.T[:3, :3], np.eye(3), atol=1e-4)
                and np.isclose(np.linalg.det(self.T[:3, :3]), 1.0, atol=1e-4)):
            raise ValueError("camera transform must be a proper rigid transform")

    def _base_camera(self, frame):
        return self.T

    def project(self, frame: RGBDFrame, pixels: list[dict]) -> list[Detection]:
        import numpy as np
        if frame.color.shape[:2] != frame.depth_m.shape:
            raise DeviceError("registered RGB/depth resolution mismatch")
        transform = self._base_camera(frame)
        height, width = frame.depth_m.shape
        output = []
        for item in pixels:
            u, v = int(round(item["u"])), int(round(item["v"]))
            if not (0 <= u < width and 0 <= v < height):
                continue
            patch = frame.depth_m[max(0, v-2):v+3, max(0, u-2):u+3]
            valid = patch[np.isfinite(patch) & (patch > 0.05) & (patch < 5.0)]
            if valid.size < 8:
                continue
            z = float(np.median(valid)) * 1000.0
            point = transform @ np.array([(u-self.K[0, 2])*z/self.K[0, 0],
                                      (v-self.K[1, 2])*z/self.K[1, 1], z, 1])
            output.append(Detection(item["label"], float(point[0]), float(point[1]),
                                    frame.stamp, item["confidence"], float(point[2])))
        return output


@dataclass(frozen=True)
class WristPose:
    # Timestamp on the camera SOURCE clock, never the HTTP receive time.
    source_stamp: float
    T_base_flange: object


class WristProjector(Projector):
    """Eye-in-hand projection. Caller supplies synchronized flange poses in mm."""

    def __init__(self, camera_matrix, T_flange_camera, pose_at, *,
                 registered: bool, max_pose_skew_s: float):
        super().__init__(camera_matrix, T_flange_camera, registered=registered)
        if not callable(pose_at) or not 0 <= max_pose_skew_s < math.inf:
            raise ValueError("synchronized pose lookup and finite tolerance required")
        self.pose_at = pose_at
        self.max_pose_skew_s = max_pose_skew_s

    def _base_camera(self, frame):
        return self.transform_at(frame.source_stamp)

    def transform_at(self, source_stamp):
        if not math.isfinite(source_stamp):
            raise DeviceError("invalid camera source time")
        pose = self.pose_at(source_stamp)
        if (not isinstance(pose, WristPose) or not math.isfinite(pose.source_stamp)
                or abs(pose.source_stamp - source_stamp) > self.max_pose_skew_s):
            raise DeviceError("no synchronized flange pose at exposure")
        base_flange = Projector(self.K, pose.T_base_flange, registered=True).T
        return base_flange @ self.T


def main() -> None:
    parser = argparse.ArgumentParser(description="Read-only real camera fruit detection")
    parser.add_argument("--config", default="config.json")
    args = parser.parse_args()
    cfg = load_config(args.config)
    robot = RobotHTTP(cfg["robot"]["http_url"])
    vc = cfg["vision"]
    source = HTTPImageSource(robot, max_age=vc["max_frame_age_s"],
                             max_skew=vc["max_rgb_depth_skew_s"], depth_unit=vc["depth_unit"])
    detector = FruitDetector(vc["weights"])
    import cv2
    try:
        while True:
            frame = source.read()
            if frame is None:
                time.sleep(0.01)
                continue
            image = frame.color.copy()
            for item in detector.detect_pixels(frame):
                x1, y1, x2, y2 = map(int, item["bbox"])
                cv2.rectangle(image, (x1, y1), (x2, y2), (20, 220, 20), 2)
                cv2.putText(image, item["label"], (x1, y1-5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (20, 220, 20), 2)
            cv2.imshow("Read-only fruit detection; Q to quit", image)
            if cv2.waitKey(1) & 0xff == ord("q"):
                break
    finally:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
