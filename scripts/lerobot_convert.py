"""Run RoboTwin's XPolicyLab LeRobot v2.1 converter with H.264 (NVENC) videos instead of AV1.

The converter only exposes the codec as a dataclass default (DatasetConfig.vcodec), not as a CLI
flag. This runs the unmodified script with that default changed in memory; nothing on disk is edited.
Run from the RoboTwin root (export_lerobot_v21.sh does this).
"""
import os
import sys

DEFAULT_LINE = 'vcodec: Literal["libsvtav1", "h264_nvenc"] = "libsvtav1"'

path = os.path.abspath("XPolicyLab/scripts/transform_lerobot_v21_format.py")
src = open(path, encoding="utf-8").read()
if src.count(DEFAULT_LINE) != 1:
    sys.exit("converter's vcodec default line changed; update scripts/lerobot_convert.py")
src = src.replace(DEFAULT_LINE, DEFAULT_LINE.replace('= "libsvtav1"', '= "h264_nvenc"'))
sys.argv = [path] + sys.argv[1:]
sys.path.insert(0, os.path.dirname(path))
exec(compile(src, path, "exec"), {"__name__": "__main__", "__file__": path})
