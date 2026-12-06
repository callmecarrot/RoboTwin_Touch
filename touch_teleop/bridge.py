"""Builds RoboTwin task environments the same way RoboTwin/scripts/collect_data.py does."""
import ast
import importlib
import inspect
import json
import os
import sys

import numpy as np
import yaml

PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DEFAULT_CONFIG = os.path.join(PROJECT_ROOT, "configs", "teleop.yml")


def load_config(path=DEFAULT_CONFIG):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


class _GripperOnlyPlanner:
    """Stand-in for RoboTwin's CuRobo planner. Teleop and replay never plan a path, and each CuRobo
    instance holds ~3 GB of GPU memory; RoboTwin only uses the planner here to interpolate the
    gripper during scene setup (same code as CuroboPlanner.plan_grippers)."""

    def plan_grippers(self, now_val, target_val):
        n = 200
        return {"num_step": n, "per_step": (target_val - now_val) / n,
                "result": np.linspace(now_val, target_val, n)}

    def update_point_cloud(self, *a, **k):
        pass

    def plan_path(self, *a, **k):
        raise RuntimeError("motion planning is disabled in teleop")

    plan_batch = plan_path


def _disable_motion_planner():
    from envs.robot.robot import Robot

    def set_planner(self, scene=None):
        self.communication_flag = False
        self.left_planner = self.right_planner = _GripperOnlyPlanner()

    Robot.set_planner = set_planner


class RoboTwinBridge:
    def __init__(self, cfg: dict, task_name: str):
        root = os.path.expanduser(os.environ.get("ROBOTWIN_ROOT", cfg["robotwin_root"]))
        self.root = os.path.abspath(os.path.join(PROJECT_ROOT, root))   # relative = to this project
        os.chdir(self.root)  # RoboTwin resolves assets relative to its root
        if self.root not in sys.path:
            sys.path.insert(0, self.root)
        from envs._GLOBAL_CONFIGS import CONFIGS_PATH

        self.task_name = task_name
        _disable_motion_planner()
        self.env = getattr(importlib.import_module(f"envs.{task_name}"), task_name)()

        args = load_config(os.path.join(CONFIGS_PATH, f"{cfg['task_config']}.yml"))
        emb = args["embodiment"][0]   # one dual-arm embodiment (aloha-agilex)
        robot_file = load_config(os.path.join(CONFIGS_PATH, "_embodiment_config.yml"))[emb]["file_path"]
        emb_cfg = load_config(os.path.join(robot_file, "config.yml"))
        args.update(
            task_name=task_name,
            left_robot_file=robot_file, right_robot_file=robot_file, dual_arm_embodied=True,
            left_embodiment_config=emb_cfg, right_embodiment_config=emb_cfg, embodiment_name=str(emb),
            task_config=cfg["data_name"],
            save_path=os.path.join(self.root, "data", cfg["data_name"], task_name, str(emb).replace("-", "_")),
            render_freq=0,            # the app drives its own viewer
            need_plan=True, save_data=True, collect_data=True,
        )
        self.args = args
        self.save_path = args["save_path"]
        os.makedirs(self.save_path, exist_ok=True)

    # ---------------------------------------------------------------- file layout
    def raw_dir(self):
        return os.path.join(self.save_path, "teleop_raw")

    def raw_path(self, idx):
        return os.path.join(self.raw_dir(), f"episode_{idx:07d}.pkl")

    def hdf5_path(self, idx):
        return os.path.join(self.save_path, "data", f"episode_{idx:07d}.hdf5")

    def _seed_file(self):
        return os.path.join(self.save_path, "seed.txt")

    def saved_seeds(self):
        if not os.path.exists(self._seed_file()):
            return []
        with open(self._seed_file()) as f:
            return [int(s) for s in f.read().split()]

    def append_seed(self, seed):
        with open(self._seed_file(), "w") as f:
            f.write(" ".join(str(s) for s in self.saved_seeds() + [int(seed)]) + " ")

    def next_episode_index(self):
        i = 0
        while os.path.exists(self.hdf5_path(i)) or os.path.exists(self.raw_path(i)):
            i += 1
        return i

    def setup(self, episode_idx: int, seed: int):
        self.env.setup_demo(now_ep_num=episode_idx, seed=seed, **self.args)
        self.env.set_path_lst(self.args)

    # ---------------------------------------------------------------- language instructions
    def task_instruction_info(self, arm: str) -> dict:
        """Placeholder values ({A}, {B}, {a} ...) for the instruction templates.

        RoboTwin fills these in each task's scripted ``play_once`` (``self.info["info"] = {...}``),
        which teleop never runs. Evaluate that same dict expression against the live env: object ids
        come from attributes set in ``load_actors``; local arm variables (arm_tag, ...) become `arm`.
        """
        env = self.env
        out = {}
        try:
            src = inspect.getsource(type(env).play_once)
            tree = ast.parse(inspect.cleandoc("\n" + src) if src[:1].isspace() else src)
        except Exception:
            tree = None
        expr = None
        for node in ast.walk(tree) if tree is not None else ():
            if (isinstance(node, ast.Assign) and len(node.targets) == 1
                    and ast.unparse(node.targets[0]).replace("'", '"') == 'self.info["info"]'
                    and isinstance(node.value, ast.Dict)):
                expr = node.value

        class _Locals(dict):
            def __missing__(self, name):
                if "arm" in name:
                    return arm
                raise KeyError(name)

        g = vars(inspect.getmodule(type(env)))
        for k, v in zip(expr.keys, expr.values) if expr is not None else ():
            try:
                out[ast.literal_eval(k)] = str(eval(compile(ast.Expression(v), "<info>", "eval"), g,
                                                    _Locals(self=env)))
            except Exception:
                pass   # depends on something only play_once computes; leave unresolved
        out["{a}"] = arm
        return out

    def full_description(self):
        try:
            with open(os.path.join(self.root, "description", "task_instruction", f"{self.task_name}.json")) as f:
                return json.load(f)["full_description"].replace("<", "").replace(">", "").strip()
        except Exception:
            return self.task_name.replace("_", " ")

    def make_instructions(self, seed, info, num=100):
        """{'seen': [...], 'unseen': [...]} from RoboTwin's templates for this task."""
        desc = {"seen": [], "unseen": []}
        try:
            from description.utils.generate_episode_instructions import generate_episode_descriptions

            gen = generate_episode_descriptions(self.task_name, [info], num, seed=seed)
            if gen:
                desc = {k: [s for s in gen[0].get(k, []) if "{" not in s] for k in desc}
        except Exception as e:  # templates missing / malformed
            print(f"[teleop] instruction generation failed: {e}")
        if not desc["seen"]:
            desc = {"seen": [self.full_description()], "unseen": [self.full_description()]}
        return desc

    def write_instructions(self, episode_idx, seed, info):
        desc = self.make_instructions(seed, info)
        d = os.path.join(self.save_path, "instruction")
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, f"episode_{episode_idx:07d}.json"), "w", encoding="utf-8") as f:
            json.dump({"seed": seed, **desc}, f, ensure_ascii=False, indent=2)
        return desc
