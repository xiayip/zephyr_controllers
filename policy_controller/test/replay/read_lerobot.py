#!/usr/bin/env python3
"""Stream Zephyr 30 Hz LeRobot samples into the offline replay executable."""

import argparse
import itertools
import json
import math
from pathlib import Path

import pyarrow.parquet as pq


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path, help="LeRobot root with meta/info.json and data/")
    root = parser.parse_args().dataset
    info = json.loads((root / "meta/info.json").read_text())
    arm = [f"joint{i}" for i in range(1, 7)]
    joints = arm + ["omni_picker_finger_joint"]
    fields = {"observation.state": joints, "action": joints, "mit.velocity_reference": arm}
    if info["fps"] != 30:
        parser.error("expected a 30 Hz dataset")
    for key, names in fields.items():
        if info["features"][key]["names"] != names:
            parser.error(f"wrong joint order in {key}")

    data = pq.read_table(root / "data", columns=["episode_index", "frame_index", "timestamp", *fields])
    if not len(data) or len(data) != info["total_frames"]:
        parser.error("empty or incomplete dataset")
    data = data.sort_by([("episode_index", "ascending"), ("frame_index", "ascending")])
    print(info["total_episodes"])
    for episode, rows in itertools.groupby(data.to_pylist(), key=lambda row: row["episode_index"]):
        frames = list(rows)
        print(episode, len(frames))
        for i, frame in enumerate(frames):
            if frame["frame_index"] != i or not math.isclose(frame["timestamp"], i / 30, abs_tol=1e-4):
                parser.error(f"broken time base at episode {episode}, frame {i}")
            for key, names in fields.items():
                if len(frame[key]) != len(names) or not all(map(math.isfinite, frame[key])):
                    parser.error(f"invalid {key} at episode {episode}, frame {i}")
            print(*itertools.chain.from_iterable(frame[key] for key in fields))


if __name__ == "__main__":
    main()
