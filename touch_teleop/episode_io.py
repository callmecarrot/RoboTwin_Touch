"""Episode logs and their rendering into RoboTwin HDF5 by deterministic replay.

Live teleop never renders the ray-traced data cameras (~250 ms/frame). It logs the exact command
of every physics step and the steps at which frames are due. The renderer rebuilds the same scene
from the same seed, re-applies the identical commands (same calls, same order) and takes the
pictures at those steps.
"""
import json
import os
import pickle
import time

import numpy as np


# ------------------------------------------------------------------ per-step command
def command_row(lq, lqd, rq, rqd, grip_left, grip_right) -> np.ndarray:
    return np.concatenate([lq, lqd, rq, rqd, [grip_left, grip_right]]).astype(np.float64)


def apply_command(robot, row: np.ndarray):
    """Set drive targets for both arms and grippers. The caller then calls scene.step()."""
    nl, nr = len(robot.left_arm_joints), len(robot.right_arm_joints)
    lq, lqd = row[:nl], row[nl:2 * nl]
    rq, rqd = row[2 * nl:2 * nl + nr], row[2 * nl + nr:2 * nl + 2 * nr]
    for joints, q, qd in ((robot.left_arm_joints, lq, lqd), (robot.right_arm_joints, rq, rqd)):
        for j, qi, qdi in zip(joints, q, qd):
            j.set_drive_target(float(qi))
            j.set_drive_velocity_target(float(qdi))
    robot.set_gripper(float(row[-2]), "left")
    robot.set_gripper(float(row[-1]), "right")
    robot._entity_qf(robot.left_entity)
    if robot.right_entity is not robot.left_entity:
        robot._entity_qf(robot.right_entity)


def robot_qpos(robot) -> np.ndarray:
    q = [robot.left_entity.get_qpos()]
    if robot.right_entity is not robot.left_entity:
        q.append(robot.right_entity.get_qpos())
    return np.concatenate(q)


# ------------------------------------------------------------------ raw logs
def save_raw(path: str, raw: dict):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path + ".tmp", "wb") as f:
        pickle.dump(raw, f, protocol=pickle.HIGHEST_PROTOCOL)
    os.replace(path + ".tmp", path)


def load_raw(path: str) -> dict:
    with open(path, "rb") as f:
        return pickle.load(f)


def _write_scene_info(bridge, idx, info):
    p = os.path.join(bridge.save_path, "scene_info.json")
    db = {}
    if os.path.exists(p):
        with open(p, "r", encoding="utf-8") as f:
            db = json.load(f)
    db[f"episode_{idx}"] = info
    with open(p, "w", encoding="utf-8") as f:
        json.dump(db, f, ensure_ascii=False, indent=4, default=str)


# ------------------------------------------------------------------ rendering
def render_episode(bridge, raw: dict, wait_fn=None) -> dict:
    """Rebuild the scene from raw['seed'], replay the commands, take the pictures, write HDF5.

    wait_fn (optional) is called before every ray-traced picture; the background worker uses it to
    hold off while the operator is teleoperating, so it never steals the GPU from the viewer."""
    idx, seed = raw["episode_index"], raw["seed"]
    t0 = time.time()
    bridge.setup(idx, seed)
    env, robot = bridge.env, bridge.env.robot
    frame_at = {int(s): i for i, s in enumerate(raw["frame_steps"])}
    logged_q = raw["qpos"] if "qpos" in raw else raw["teleop"]["qpos"]   # older logs nest it
    max_dev = 0.0
    for step, row in enumerate(raw["commands"], start=1):
        apply_command(robot, row)
        env.scene.step()
        k = frame_at.get(step)
        if k is not None:
            if wait_fn is not None:
                wait_fn()
            env._take_picture()
            max_dev = max(max_dev, float(np.max(np.abs(robot_qpos(robot) - logged_q[k]))))

    info = dict(env.info)
    info["info"] = raw["info"]
    info["teleop"] = {"success": raw["success"], "arm_use_s": raw.get("arm_use_s"),
                      "frames": len(frame_at), "replay_max_qpos_dev": max_dev}
    _write_scene_info(bridge, idx, info)
    desc = bridge.write_instructions(idx, seed, raw["info"])
    env.ep_num = idx
    env.merge_pkl_to_hdf5_video(instructions=desc["seen"])
    env.remove_data_cache()
    try:
        env.close_env(clear_cache=True)
    except Exception:
        pass
    h5 = bridge.hdf5_path(idx)
    flag = "OK" if max_dev < 1e-3 else "WARNING: replay diverged from live run"
    print(f"[render] episode {idx}: {len(frame_at)} frames in {time.time() - t0:.1f}s, "
          f"replay max |dq|={max_dev:.2e} rad ({flag}) -> {h5}")
    return {"episode_index": idx, "hdf5": h5, "max_qpos_dev": max_dev}


def render_worker_main(cfg: dict, task_name: str, queue, status_queue, pause):
    """Background process: renders the raw episodes posted on `queue` (paths); None stops it.

    `pause` is a shared flag the live app sets while the operator is moving the robot; ray tracing
    waits for it to clear, otherwise the viewer stalls."""
    import traceback
    import warnings

    warnings.filterwarnings("ignore")
    os.nice(10)   # replay physics / encoding must not compete with the live loop for CPU either

    def wait_fn():
        while pause.value:
            time.sleep(0.05)

    from .bridge import RoboTwinBridge

    bridge = RoboTwinBridge(cfg, task_name)
    while True:
        path = queue.get()
        if path is None:
            break
        try:
            status_queue.put(("done", render_episode(bridge, load_raw(path), wait_fn)))
        except Exception as e:  # keep the worker alive; the raw log stays for render_pending.py
            traceback.print_exc()
            status_queue.put(("error", f"{path}: {e!r}"))
