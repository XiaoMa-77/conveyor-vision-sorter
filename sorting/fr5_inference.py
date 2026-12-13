"""Private fixed-size RGB pipe for the isolated PyTorch interpreter."""

import json
from pathlib import Path
import sys


def main():
    output = sys.stdout
    sys.stdout = sys.stderr  # Keep library diagnostics out of the JSON stream.
    from .fr5_vision import HEIGHT, WIDTH, load_detector, np, predict_boxes

    model = load_detector(Path(sys.argv[1]))
    device = sys.argv[2]
    size = HEIGHT * WIDTH * 3
    while frame := sys.stdin.buffer.read(size):
        rgb = np.frombuffer(frame, dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
        rows = predict_boxes(model, rgb, device)
        print(json.dumps(rows, allow_nan=False), file=output, flush=True)


if __name__ == "__main__":
    main()
