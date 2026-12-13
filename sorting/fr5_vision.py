"""Detect colored objects in the simulated belt camera's RGB pixels."""

from collections import Counter
import math
from time import perf_counter

from .fr5_scene import BELT_CAMERA, BELT_TOP, BELT_X, BELT_Y, RADIUS
from .fr5_sim import mujoco, np
from .tracking import Detection


WIDTH, HEIGHT = 480, 272
CENTER_Z = BELT_TOP + RADIUS


def components(mask):
    """Yield connected pixels as (rows, columns), in deterministic scan order."""
    rows, cols = np.nonzero(mask)
    pending = set(zip(rows.tolist(), cols.tolist()))
    for y, x in zip(rows.tolist(), cols.tolist()):
        if (y, x) not in pending:
            continue
        pending.remove((y, x))
        group = [(y, x)]
        for row, col in group:
            for pixel in ((row-1, col), (row+1, col), (row, col-1), (row, col+1)):
                if pixel in pending:
                    pending.remove(pixel)
                    group.append(pixel)
        yield np.array(group).T


def belt_points(model, data):
    camera = model.camera(BELT_CAMERA)
    rotation = data.cam_xmat[camera.id].reshape(3, 3)
    origin = data.cam_xpos[camera.id].copy()
    f = HEIGHT / (2 * math.tan(math.radians(float(model.cam_fovy[camera.id])) / 2))
    row, col = np.indices((HEIGHT, WIDTH))
    rays = np.stack(((col + 0.5 - WIDTH/2)/f, (HEIGHT/2 - row - 0.5)/f,
                     -np.ones_like(row)), axis=-1) @ rotation.T
    return origin + rays * ((CENTER_Z - origin[2]) / rays[..., 2])[..., None]


def annotated_frame(rgb, boxes):
    from PIL import Image, ImageDraw

    image = Image.fromarray(rgb)
    draw = ImageDraw.Draw(image)
    for label, x0, y0, x1, y1 in boxes:
        draw.rectangle((x0, y0, x1, y1), outline="white", width=2)
        draw.text((x0, max(0, y0-13)), label, fill="white", stroke_width=1, stroke_fill="black")
    return image


class BeltVision:
    """RGB masks and a calibrated belt plane. Capture receives physics data for rendering only."""

    def __init__(self, model, data):
        self.points = belt_points(model, data)
        x, y = self.points[..., 0], self.points[..., 1]
        # Allow silhouettes near the extreme positions to extend past the center ROI.
        self.roi = ((x >= BELT_X[0]-.06) & (x <= BELT_X[1]+.06)
                    & (y >= BELT_Y[0]-.06) & (y <= BELT_Y[1]+.06))
        self.renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)
        self.reset()

    def reset(self):
        self.frames = self.empty_frames = 0
        self.totals = Counter()
        self.capture_seconds = 0.0
        self.last_frame = None
        self.boxes = []
        self.preview_frame = None
        self.preview_boxes = []

    def close(self):
        self.renderer.close()

    def detect(self, rgb, stamp):
        red, green, blue = rgb.astype(np.float32).transpose(2, 0, 1)
        masks = {
            "apple": (red > 60) & (green < .47*red) & (blue < .62*red),
            "orange": (red > 90) & (green >= .47*red) & (green < .85*red) & (blue < .40*red),
            "other": (blue > 75) & (red < .48*blue) & (green < .65*blue),
        }
        self.boxes = []
        detections = []
        for label, mask in masks.items():
            for rows, cols in components(mask & self.roi):
                if not 65 <= len(rows) <= 1800:
                    continue
                x, y, z = self.points[rows, cols].mean(axis=0)
                if not (BELT_X[0]-.015 <= x <= BELT_X[1]+.015
                        and BELT_Y[0] <= y <= BELT_Y[1]):
                    continue
                detections.append(Detection(label, 1000*x, 1000*y, stamp, 1.0, 1000*z))
                self.boxes.append((label, int(cols.min()), int(rows.min()),
                                   int(cols.max()), int(rows.max())))
        return detections

    def capture(self, data):
        started = perf_counter()
        self.renderer.update_scene(data, camera=BELT_CAMERA)
        self.last_frame = self.renderer.render()
        detections = self.detect(self.last_frame, data.time)
        if self.preview_frame is None or len(self.boxes) > len(self.preview_boxes):
            self.preview_frame = self.last_frame.copy()
            self.preview_boxes = self.boxes.copy()
        self.frames += 1
        self.empty_frames += not detections
        self.totals.update(d.label for d in detections)
        self.capture_seconds += perf_counter()-started
        return detections

    def save_frame(self, destination):
        if self.preview_frame is None:
            raise RuntimeError("No belt camera frame is available")
        image = annotated_frame(self.preview_frame, self.preview_boxes)
        destination.parent.mkdir(parents=True, exist_ok=True)
        image.save(destination)

    def report(self):
        return {"frames": self.frames, "empty_frames": self.empty_frames,
                "detections": dict(self.totals),
                "mean_capture_ms": round(1000*self.capture_seconds/max(1, self.frames), 2)}


class YoloBeltVision(BeltVision):
    """Use the same calibration and capture loop with a three-class detector."""

    def __init__(self, model, data, weights, device):
        self.detector = load_detector(weights)
        self.weights = weights.name
        self.device = device
        super().__init__(model, data)

    def detect(self, rgb, stamp):
        rows = predict_boxes(self.detector, rgb, self.device)
        detections, self.boxes = project_boxes(rows, self.points, stamp)
        return detections

    def report(self):
        return dict(super().report(), weights=self.weights, device=self.device, confidence=.6)


LABELS = ("apple", "orange", "other")


def load_detector(weights):
    if not weights.is_file():
        raise FileNotFoundError(f"Missing {weights}. Run scripts/train_fr5_yolo.py first")
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise ValueError("Install requirements-fr5-yolo.txt to use YOLO") from exc
    detector = YOLO(str(weights))
    if detector.task != "detect" or detector.names != dict(enumerate(LABELS)):
        raise ValueError("Expected FR5 detection weights with classes apple, orange, other")
    return detector


def predict_boxes(detector, rgb, device):
    # Ultralytics expects BGR for ndarray sources. No segmentation at inference.
    result = detector.predict(source=np.ascontiguousarray(rgb[:, :, ::-1]),
                              imgsz=416, conf=.6, agnostic_nms=True, iou=.45,
                              device=device, verbose=False)[0]
    return result.boxes.data.tolist()


def project_boxes(rows, points, stamp):
    boxes = []
    detections = []
    for x0, y0, x1, y1, confidence, cls in rows:
        # Full fruits span 26–30 pixels here. Ignore thin fragments at the fingers.
        if min(x1-x0, y1-y0) < 18:
            continue
        col, row = int((x0+x1)/2), int((y0+y1)/2)
        if not (0 <= col < WIDTH and 0 <= row < HEIGHT):
            continue
        x, y, z = points[row, col]
        if not (BELT_X[0]-.015 <= x <= BELT_X[1]+.015 and BELT_Y[0] <= y <= BELT_Y[1]):
            continue
        label = LABELS[int(cls)]
        detections.append(Detection(label, 1000*x, 1000*y, stamp, confidence, 1000*z))
        boxes.append((label, int(x0), int(y0), int(x1), int(y1)))
    return detections, boxes
