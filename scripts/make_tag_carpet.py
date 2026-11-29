#!/usr/bin/env python3
"""Copy a map and cover its floor with ground AprilTags, so camera flow has texture.

    python3 scripts/make_tag_carpet.py maps/tag_sandbox maps/flow_sandbox
"""

import argparse
import shutil
from pathlib import Path

import numpy as np
import yaml

CELL_M = 0.40                  # one tag per grid cell
SIZE_RANGE_M = (0.14, 0.27)    # small enough that rotated tags never overlap
X_RANGE_M = (-3.0, 3.0)        # carpet area around the spawn point
Y_RANGE_M = (-2.6, 5.0)
CLEAR_M = 0.20                 # bare floor around objects, so detectors can see them
OBJECT_LAYERS = ("citizens", "traffic_signs", "vehicles")
DRONE = "map_0/vehicle_0"
PREFIX = "map_0/tag_carpet_"


def carpet_tags(seed, existing, objects):
    """(x, y, yaw, size, id) for each tag on a jittered grid.

    existing: (x, y, size, id) of ground tags already in the base map.
    objects: (x, y) of props that must stay clear of tags.
    """
    rng = np.random.default_rng(seed)
    used_ids = {tag_id for *_, tag_id in existing}
    ids = (i for i in range(587) if i not in used_ids)  # 36h11 has 587 ids
    tags = []
    for x in np.arange(X_RANGE_M[0] + CELL_M / 2, X_RANGE_M[1], CELL_M):
        for y in np.arange(Y_RANGE_M[0] + CELL_M / 2, Y_RANGE_M[1], CELL_M):
            # Skip cells that would touch a tag from the base map
            if any(np.hypot(x - ex, y - ey) < (es + CELL_M) / np.sqrt(2) for ex, ey, es, _ in existing):
                continue
            size = rng.uniform(*SIZE_RANGE_M)
            slack = (CELL_M - size * np.sqrt(2)) / 2
            tx, ty = np.array([x, y]) + rng.uniform(-slack, slack, 2)
            yaw = rng.uniform(0, 2 * np.pi)
            # Skip tags whose footprint comes too close to a prop
            if any(np.hypot(tx - ox, ty - oy) < CLEAR_M + size / np.sqrt(2) for ox, oy in objects):
                continue
            tags.append((tx, ty, yaw, size, next(ids)))
    return tags


def props(map_dir):
    """Keys of the duckies, signs and vehicles placed in a map."""
    keys = []
    for layer in OBJECT_LAYERS:
        path = map_dir / f"{layer}.yaml"
        if path.exists():
            keys += list((yaml.safe_load(path.read_text()) or {}).get(layer) or {})
    return keys


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("base_map", type=Path)
    parser.add_argument("out_map", type=Path)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    if args.out_map.exists():
        shutil.rmtree(args.out_map)
    shutil.copytree(args.base_map, args.out_map, ignore=shutil.ignore_patterns("*_baseline_*"))

    frames_path = args.out_map / "frames.yaml"
    tags_path = args.out_map / "ground_tags.yaml"
    frames = yaml.safe_load(frames_path.read_text())
    ground = yaml.safe_load(tags_path.read_text())
    ground["ground_tags"] = ground.get("ground_tags") or {}
    pose = lambda key: frames["frames"][key]["pose"]
    existing = [(pose(k)["x"], pose(k)["y"], t["size"], t["id"]) for k, t in ground["ground_tags"].items()]
    objects = [(pose(k)["x"], pose(k)["y"]) for k in props(args.out_map) if k != DRONE]

    for i, (x, y, yaw, size, tag_id) in enumerate(carpet_tags(args.seed, existing, objects)):
        key = f"{PREFIX}{i}"
        frames["frames"][key] = {
            "relative_to": None,
            "pose": {"x": round(float(x), 3), "y": round(float(y), 3), "z": 0.001,
                     "roll": 0.0, "pitch": 0.0, "yaw": round(float(yaw), 3)},
        }
        ground["ground_tags"][key] = {"size": round(float(size), 3), "id": tag_id, "family": "36h11"}

    frames_path.write_text(yaml.safe_dump(frames, sort_keys=False))
    tags_path.write_text(yaml.safe_dump(ground, sort_keys=False))
    print(f"{args.out_map}: {len(ground['ground_tags'])} ground tags")


if __name__ == "__main__":
    main()
