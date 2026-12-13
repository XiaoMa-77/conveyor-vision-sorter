"""Fine-tune a local YOLO11n checkpoint and evaluate the validation winner on test."""

import argparse
import json
from pathlib import Path
import shutil

from ultralytics import YOLO


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=Path("datasets/fr5/dataset.yaml"))
    parser.add_argument("--base", type=Path, default=Path("models/yolo11n.pt"))
    parser.add_argument("--output", type=Path, default=Path("models/fr5-yolo11n.pt"))
    parser.add_argument("--epochs", type=int, default=20)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    for path in (args.data, args.base):
        if not path.is_file():
            parser.error(f"Missing {path}")
    if args.output.exists():
        parser.error("Choose an unused --output checkpoint path")
    project = str(Path("runs/fr5").resolve())
    common = dict(data=str(args.data.resolve()), imgsz=416, batch=args.batch,
                  device=args.device, workers=2, project=project, plots=False)
    model = YOLO(str(args.base))
    model.train(**common, name="train", epochs=args.epochs, seed=42, amp=False,
                mosaic=.25, close_mosaic=4, hsv_h=.005, hsv_s=.2, hsv_v=.2,
                translate=.08, scale=.2, cache=False)
    best = model.trainer.best
    detector = YOLO(str(best))
    metrics = detector.val(**common, name="test", split="test")
    result = {"precision": metrics.box.mp, "recall": metrics.box.mr,
              "map50": metrics.box.map50, "map50_95": metrics.box.map,
              "ap50_95": {name: float(metrics.box.maps[i]) for i, name in detector.names.items()}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(best, args.output)
    report = best.parent.parent / "test.json"
    report.write_text(json.dumps(result, indent=2, default=float)+"\n")
    print(report, result, args.output)


if __name__ == "__main__":
    main()
