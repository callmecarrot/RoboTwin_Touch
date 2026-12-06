"""Render every saved teleop log (teleop_raw/*.pkl) that has no HDF5 yet, e.g. after the
background renderer was interrupted. --force re-renders episodes that already have one.

    python scripts/render_pending.py beat_block_hammer [--force]
"""
import argparse
import glob
import os
import sys
import warnings

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
warnings.filterwarnings("ignore")
from touch_teleop.bridge import DEFAULT_CONFIG, RoboTwinBridge, load_config  # noqa: E402
from touch_teleop.episode_io import load_raw, render_episode  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("task")
    ap.add_argument("--config", default=DEFAULT_CONFIG)
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args()

    bridge = RoboTwinBridge(load_config(args.config), args.task)
    todo = [p for p in sorted(glob.glob(os.path.join(bridge.raw_dir(), "episode_*.pkl")))
            if args.force or not os.path.exists(bridge.hdf5_path(int(os.path.basename(p)[8:-4])))]
    print(f"{len(todo)} episode(s) to render in {bridge.save_path}")
    for p in todo:
        render_episode(bridge, load_raw(p))


if __name__ == "__main__":
    main()
