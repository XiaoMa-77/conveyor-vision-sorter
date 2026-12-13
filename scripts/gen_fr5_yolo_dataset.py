"""Sample paired RGB and visible geometry IDs from independent FR5 rollouts."""

import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

from PIL import Image

from sorting.fr5_scene import BELT_CAMERA
from sorting.fr5_sorting import SortingSimulation
from sorting.fr5_vision import HEIGHT, WIDTH, mujoco, np

LABELS = ("apple", "orange", "other")
SPLITS = {"train": range(100, 116), "val": range(200, 204), "test": range(300, 304)}


def annotations(seg, targets):
    height, width = seg.shape[:2]
    geoms = seg[:, :, 1] == mujoco.mjtObj.mjOBJ_GEOM
    for geom_id, label in targets:
        rows, cols = np.nonzero(geoms & (seg[:, :, 0] == geom_id))
        if len(rows) < 48:
            continue
        x0, x1 = cols.min(), cols.max() + 1
        y0, y1 = rows.min(), rows.max() + 1
        yield (LABELS.index(label), (x0+x1)/(2*width), (y0+y1)/(2*height),
               (x1-x0)/width, (y1-y0)/height)


def sample(root, split, seed, counts, seen):
    sim = SortingSimulation(seed, count=2 + seed % 5, speed=.02 + .005*(seed % 4),
                            grasp_mode="contact")
    targets = [(sim.model.geom(i.name+"_geom").id, i) for i in sim.items]
    with mujoco.Renderer(sim.model, height=HEIGHT, width=WIDTH) as renderer:
        for frame in range(48):
            while sim.data.time < frame * .48 and not sim.complete:
                sim.step()
            renderer.update_scene(sim.data, camera=BELT_CAMERA)
            rgb = renderer.render()
            digest = sha256(rgb.tobytes()).digest()
            if digest in seen:
                if sim.complete:
                    break
                continue
            seen.add(digest)
            renderer.enable_segmentation_rendering()
            seg = renderer.render()
            renderer.disable_segmentation_rendering()
            boxes = list(annotations(seg, [(g, i.label) for g, i in targets if i.state == "belt"]))
            stem = f"{seed}_{frame:03d}"
            Image.fromarray(rgb).save(root/"images"/split/(stem+".png"), compress_level=1)
            (root/"labels"/split/(stem+".txt")).write_text(
                "".join("%d %.8f %.8f %.8f %.8f\n" % box for box in boxes))
            counts["images"] += 1
            counts["empty"] += int(not boxes)
            counts.update(LABELS[b[0]] for b in boxes)
            if sim.complete:
                break


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("datasets/fr5"))
    root = parser.parse_args().output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    summary = {}
    seen = set()
    for split, seeds in SPLITS.items():
        for folder in ("images", "labels"):
            (root/folder/split).mkdir(parents=True)
        counts = Counter()
        for seed in seeds:
            sample(root, split, seed, counts, seen)
            print(split, seed, dict(counts), flush=True)
        if any(not counts[label] for label in LABELS):
            raise RuntimeError(f"Missing class in {split}")
        summary[split] = dict(counts, seeds=list(seeds))
    config = {"path": str(root), "names": LABELS, **{s: f"images/{s}" for s in SPLITS}}
    (root/"dataset.yaml").write_text(json.dumps(config, indent=2))
    (root/"summary.json").write_text(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
