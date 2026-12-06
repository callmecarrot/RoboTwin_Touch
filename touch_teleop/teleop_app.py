"""Touch X teleoperation + data collection for RoboTwin.

    bash scripts/run_teleop.sh <task_name>

Keys (the viewer window must have focus):
  hold stylus button : drag / rotate the active gripper (released = arm stops)
  s                  : switch active arm          g : open / close the active gripper
  n                  : save the episode now (also auto-saved on task success)
  x                  : discard the episode, load a new scene
  c                  : back to the head-camera view
  q                  : quit (the unsaved episode is discarded)

Live teleop logs the exact per-physics-step commands; a background process replays them on the
same seed, renders RoboTwin's ray-traced cameras and writes
  <robotwin_root>/data/<data_name>/<task>/aloha_agilex/data/episode_XXXXXXX.hdf5
(RoboTwin's native format). The raw logs stay in teleop_raw/.
"""
import argparse
import multiprocessing as mp
import queue as queue_mod
import time

import numpy as np

from .arm_controller import ArmController
from .bridge import DEFAULT_CONFIG, RoboTwinBridge, load_config
from .episode_io import apply_command, command_row, render_worker_main, robot_qpos, save_raw
from .haptic_feedback import HapticFeedback
from .transforms import limit_step, mat_from_rotvec, orthonormalize, rotvec_from_mat

SUBSTEPS = 3                # 4 ms physics steps per control tick -> 83 Hz control
STYLUS_BUTTONS = 0b11       # the two stylus buttons; other bits of HD_CURRENT_BUTTONS must not engage
RECORD_HZ = 15              # must match RoboTwin's observation.collect_freq
VIEWER_FPS = 30
SUCCESS_HOLD_S = 0.6        # task must stay successful this long before auto-save
RENDER_PAUSE_HOLD_S = 1.5   # background ray tracing waits while the clutch is held and this long after
# IK solutions are used only if they really reach the command and stay on the same arm configuration;
# otherwise the command backs off (no sudden elbow / wrist flips near the workspace boundary).
IK_POS_TOL, IK_ROT_TOL = 0.01, 0.1   # m, rad
IK_MAX_JOINT_JUMP = 0.4              # rad per tick; larger = IK switched configuration
IK_MIN_SIGMA = 0.012                 # min Jacobian singular value (~0.04 normally, 0 = arm stretched)


class ClutchMapper:
    """Relative (clutched) mapping from device motion to a TCP target in the world frame."""

    def __init__(self, R_dev2world, pos_scale, rot_scale):
        self.R = orthonormalize(np.asarray(R_dev2world, dtype=float))
        self.pos_scale, self.rot_scale = pos_scale, rot_scale
        self.T_dev_ref = self.T_tcp_ref = None

    def anchor(self, T_dev, T_tcp):
        self.T_dev_ref, self.T_tcp_ref = T_dev.copy(), T_tcp.copy()

    def target(self, T_dev):
        out = np.eye(4)
        out[:3, 3] = self.T_tcp_ref[:3, 3] + self.pos_scale * (self.R @ (T_dev[:3, 3] - self.T_dev_ref[:3, 3]))
        dR = self.R @ (T_dev[:3, :3] @ self.T_dev_ref[:3, :3].T) @ self.R.T
        dR = mat_from_rotvec(self.rot_scale * rotvec_from_mat(dR))
        out[:3, :3] = orthonormalize(dR @ self.T_tcp_ref[:3, :3])
        return out

    def clamp_to(self, target, T_actual, max_lin, max_ang):
        """Keep the target within max_lin / max_ang of the real TCP by sliding the anchor, so pushing
        into an obstacle saturates the force instead of winding up a dead zone."""
        d = target[:3, 3] - T_actual[:3, 3]
        n = np.linalg.norm(d)
        if n > max_lin:
            excess = d * (1 - max_lin / n)
            self.T_tcp_ref[:3, 3] -= excess
            target[:3, 3] -= excess
        rv = rotvec_from_mat(target[:3, :3] @ T_actual[:3, :3].T)
        a = np.linalg.norm(rv)
        if a > max_ang:
            corr = mat_from_rotvec(-rv * (1 - max_ang / a))
            self.T_tcp_ref[:3, :3] = orthonormalize(corr @ self.T_tcp_ref[:3, :3])
            target[:3, :3] = orthonormalize(corr @ target[:3, :3])
        return target


class TeleopApp:
    def __init__(self, cfg: dict, task_name: str, device, headless: bool = False, keys=None):
        """`headless` / `keys` (callable returning pressed keys) are for tests with a fake device."""
        self.cfg, self.task_name, self.device = cfg, task_name, device
        self.headless, self.key_source = headless, keys
        self.bridge = RoboTwinBridge(cfg, task_name)
        dc = cfg["device"]
        self.mapper = ClutchMapper(dc["R_device_to_world"], dc["position_scale"], dc["rotation_scale"])
        self.cc = cfg["control"]
        self.active_arm = self.cc["start_arm"]
        self.viewer = self.marker = None
        self.saved_count = 0
        self.rendered = []
        self.pending = 0
        self._last_engaged_t = -1e9
        self._inst_cache = {}
        self.env = self.ep = None

    # ---------------------------------------------------------------- background renderer
    def _start_worker(self):
        ctx = mp.get_context("spawn")
        self._q, self._status = ctx.Queue(), ctx.Queue()
        self._render_pause = ctx.Value("b", 0, lock=False)
        self._worker = ctx.Process(target=render_worker_main,
                                   args=(self.cfg, self.task_name, self._q, self._status, self._render_pause))
        self._worker.start()

    def _poll_worker(self):
        try:
            while True:
                kind, res = self._status.get_nowait()
                self.pending -= 1
                if kind == "done":
                    self.rendered.append(res)
                else:
                    print(f"[render] FAILED {res}")
        except queue_mod.Empty:
            pass

    def _stop_worker(self):
        self._render_pause.value = 0   # let the backlog finish
        self._q.put(None)
        self._poll_worker()
        if self.pending > 0:
            print(f"[teleop] waiting for {self.pending} episode(s) to finish rendering "
                  f"(Ctrl-C to stop; finish later with scripts/render_pending.py) ...")
        try:
            self._worker.join()
        except KeyboardInterrupt:
            self._worker.terminate()
        self._poll_worker()

    # ---------------------------------------------------------------- viewer
    def _instruction(self, arm):
        """One concrete instruction for the current scene, for the task panel (cached per arm)."""
        key = (self.ep["index"], self.ep["seed"], arm)
        if key not in self._inst_cache:
            info = self.bridge.task_instruction_info(arm)
            self._inst_cache[key] = self.bridge.make_instructions(self.ep["seed"], info, num=1)["seen"][0]
        return self._inst_cache[key]

    def _hud_lines(self):
        if self.ep is None:
            return ["loading ..."]
        a, ep = self.active_arm, self.ep
        engaged, succ, f = self._status_now
        held = self.haptics.grasped
        rec = f"REC {len(ep['frame_steps'])} frames" if ep["recording"] else \
            "not recording (press the stylus button to start)"
        return [
            f"Task: {self.task_name}    episode {ep['index']}  seed {ep['seed']}",
            f"Goal: {self._goal}",
            f"Instruction: {self._instruction(a)}",
            "",
            f"Arm: {a.upper()}   gripper: {'OPEN' if self.grip_target[a] > 0.5 else 'CLOSED'}   "
            f"clutch: {'ON' if engaged else 'off'}   force: {np.linalg.norm(f):.2f} N"
            + (f"   holding: {held.name} (~{self.haptics.object_mass(held):.2f} kg)" if held is not None else ""),
            f"{rec}   success: {'YES' if succ else 'no'}   saved: {self.saved_count}   rendering: {self.pending}"
            + (" (paused while you operate)" if self.pending and self._render_pause.value else ""),
            "keys: s arm | g gripper | n save | x discard | c view | q quit",
        ]

    def _poll_keys(self):
        if self.key_source is not None:
            return self.key_source()
        if self.viewer is None:
            return []
        return [k for k in "sgnxqc" if self.viewer.window.key_press(k)]

    # ---------------------------------------------------------------- episode lifecycle
    def _new_episode(self, seed: int):
        from envs.utils.create_actor import UnStableError

        idx = self.bridge.next_episode_index()
        while True:
            try:
                print(f"[teleop] loading {self.task_name} episode {idx} (seed {seed}) ...")
                self.bridge.setup(idx, seed)
                break
            except UnStableError as e:
                print(f"[teleop] seed {seed} unstable ({e}); trying the next one")
                self._close_env()
                seed += 1
        env = self.env = self.bridge.env
        self.robot, self.scene = env.robot, env.scene
        self.dt = self.scene.get_timestep()
        self.arms = {a: ArmController(self.robot, a) for a in ("left", "right")}
        self.contact_links = {a: arm.contact_links() for a, arm in self.arms.items()}
        self.finger_links = {a: arm.finger_links() for a, arm in self.arms.items()}
        robot_links = {l.get_name() for e in (self.robot.left_entity, self.robot.right_entity)
                       for l in e.get_links()}
        self.haptics = HapticFeedback(self.scene, robot_links, **self.cfg["force"])
        self.q_cmd = {a: arm.drive_targets() for a, arm in self.arms.items()}
        self.grip_target = {"left": float(self.robot.get_left_gripper_val()),
                            "right": float(self.robot.get_right_gripper_val())}
        self.grip_cmd = dict(self.grip_target)
        self.tcp_cmd = self.hand_target = None
        self.engaged_prev = False
        self.sim_t = 0.0
        self.ep = {"index": idx, "seed": seed, "recording": False, "next_record_t": 0.0, "success_since": None,
                   "arm_use": {"left": 0.0, "right": 0.0}, "commands": [], "frame_steps": [], "qpos": []}
        self._status_now = (False, False, np.zeros(3))
        self._goal = self.bridge.full_description()
        for a in ("left", "right"):   # precompute so switching arms never stalls the control loop
            self._instruction(a)
        print(f"[teleop] goal: {self._goal}\n[teleop] instruction: {self._instruction(self.active_arm)}")
        if not self.headless:
            if self.viewer is None:
                from .viewer import create_viewer

                self.viewer = create_viewer(self._hud_lines)
            from .viewer import ArmMarker, look_through_head_camera

            self.marker = ArmMarker(self.scene, 0.74 + float(getattr(env, "table_z_bias", 0.0)))
            self.viewer.set_scene(self.scene)
            look_through_head_camera(self.viewer, env, self.cfg["viewer"]["fovy_deg"])

    def _close_env(self):
        try:
            self.bridge.env.close_env(clear_cache=True)
        except Exception:
            pass

    def _save(self, success: bool):
        ep = self.ep
        if len(ep["frame_steps"]) < 2:
            print("[teleop] fewer than 2 frames recorded; nothing to save")
            return False
        arm = max(ep["arm_use"], key=ep["arm_use"].get)
        raw = {
            "task": self.task_name, "episode_index": ep["index"], "seed": ep["seed"],
            "commands": np.asarray(ep["commands"]),
            "frame_steps": np.asarray(ep["frame_steps"], dtype=np.int64),
            "qpos": np.asarray(ep["qpos"]),          # checks that the replay matches the live run
            "success": bool(success),
            "info": self.bridge.task_instruction_info(arm),
            "arm_use_s": dict(ep["arm_use"]),
        }
        path = self.bridge.raw_path(ep["index"])
        save_raw(path, raw)
        self.bridge.append_seed(ep["seed"])
        self.saved_count += 1
        print(f"[teleop] saved episode {ep['index']} ({len(ep['frame_steps'])} frames, success={success}) -> {path}")
        self._close_env()
        self._q.put(path)
        self.pending += 1
        return True

    # ---------------------------------------------------------------- per tick
    def _handle_keys(self, keys):
        for k in keys:
            if k == "s":
                self.active_arm = "left" if self.active_arm == "right" else "right"
                self.engaged_prev = False   # re-anchor on the next engage
            elif k == "g":
                a = self.active_arm
                self.grip_target[a] = 0.0 if self.grip_target[a] > 0.5 else 1.0
                self._start_recording()
            elif k == "c" and self.viewer is not None:
                from .viewer import look_through_head_camera

                look_through_head_camera(self.viewer, self.env, self.cfg["viewer"]["fovy_deg"])
            elif k in "nxq":
                return {"n": "save", "x": "discard", "q": "quit"}[k]
        return None

    def _start_recording(self):
        if not self.ep["recording"]:
            self.ep["recording"] = True
            self.ep["next_record_t"] = self.sim_t

    def _ik_valid(self, arm, q, q_seed, T_goal):
        """Use a solution only if FK confirms it reaches the goal, it stays on the same IK branch (no joint
        jumps) and it does not move deeper into a singular region (stretched elbow, aligned wrist)."""
        if np.abs(q - q_seed).max() > IK_MAX_JOINT_JUMP:
            return False
        s_new = arm.min_singular_value(q)
        if s_new < IK_MIN_SIGMA and s_new < arm.min_singular_value(q_seed):
            return False
        T = arm.tcp_pose_of_targets(q)
        return (np.linalg.norm(T[:3, 3] - T_goal[:3, 3]) <= IK_POS_TOL
                and np.linalg.norm(rotvec_from_mat(T[:3, :3] @ T_goal[:3, :3].T)) <= IK_ROT_TOL)

    def _safe_ik(self, arm, q_seed):
        """IK for self.tcp_cmd; if unreachable, back off towards the last reachable pose (and update
        self.tcp_cmd to what is actually commanded)."""
        T_prev, T_goal = arm.tcp_pose_of_targets(q_seed), self.tcp_cmd
        d_lin = np.linalg.norm(T_goal[:3, 3] - T_prev[:3, 3])
        d_ang = np.linalg.norm(rotvec_from_mat(T_goal[:3, :3] @ T_prev[:3, :3].T))
        for frac in (1.0, 0.5, 0.25):
            T = T_goal if frac == 1.0 else limit_step(T_prev, T_goal, frac * d_lin + 1e-9, frac * d_ang + 1e-9)
            q = arm.solve_ik(T, q_seed)
            if self._ik_valid(arm, q, q_seed, T):
                self.tcp_cmd = T
                return q
        self.tcp_cmd = T_prev   # nothing reachable: hold still (the operator feels the coupling force)
        return q_seed.copy()

    def step(self):
        """One control tick. Returns 'save_success' when the task has been solved long enough."""
        cc, ep = self.cc, self.ep
        tick_dt = SUBSTEPS * self.dt
        T_dev, buttons = self.device.read()
        engaged = bool(buttons & STYLUS_BUTTONS)
        a = self.active_arm
        arm = self.arms[a]

        # ---------------- arm command: device -> Cartesian target -> IK -> joint targets
        q_prev = {k: v.copy() for k, v in self.q_cmd.items()}
        if engaged:
            if not self.engaged_prev:
                self.tcp_cmd = arm.tcp_pose_of_targets(self.q_cmd[a])
                self.mapper.anchor(T_dev, self.tcp_cmd)
                self._start_recording()
            target = self.mapper.clamp_to(self.mapper.target(T_dev), arm.tcp_pose_actual(),
                                          cc["max_cmd_deviation"], cc["max_cmd_rot_deviation"])
            self.hand_target = target   # the force spring pulls from here, so an unreachable target is felt
            self.tcp_cmd = limit_step(self.tcp_cmd, target, cc["max_linear_speed"] * tick_dt,
                                      cc["max_angular_speed"] * tick_dt)
            q_new = self._safe_ik(arm, self.q_cmd[a])
            lim = cc["max_joint_speed"] * tick_dt
            self.q_cmd[a] = q_prev[a] + np.clip(q_new - q_prev[a], -lim, lim)
            ep["arm_use"][a] += tick_dt
        self.engaged_prev = engaged

        # ---------------- physics substeps (exactly what the renderer will replay)
        gripper_moving = False
        qd = {k: (self.q_cmd[k] - q_prev[k]) / tick_dt for k in self.q_cmd}
        for i in range(SUBSTEPS):
            s = (i + 1) / SUBSTEPS
            qi = {k: q_prev[k] + s * (self.q_cmd[k] - q_prev[k]) for k in self.q_cmd}
            for g in ("left", "right"):
                diff = self.grip_target[g] - self.grip_cmd[g]
                if abs(diff) > 1e-9:
                    gripper_moving = True
                    lim = cc["gripper_speed"] * self.dt
                    self.grip_cmd[g] += float(np.clip(diff, -lim, lim))
            row = command_row(qi["left"], qd["left"], qi["right"], qd["right"],
                              self.grip_cmd["left"], self.grip_cmd["right"])
            apply_command(self.robot, row)
            self.scene.step()
            self.sim_t += self.dt
            ep["commands"].append(row)   # every step since scene setup, so the replay is exact
            self.haptics.accumulate_contacts(self.contact_links[a], self.finger_links[a], self.dt)
            if ep["recording"] and self.sim_t + 1e-9 >= ep["next_record_t"]:
                # skip frames while nothing moves (clutch released, gripper still)
                if engaged or gripper_moving or not ep["frame_steps"]:
                    ep["frame_steps"].append(len(ep["commands"]))
                    ep["qpos"].append(robot_qpos(self.robot))
                ep["next_record_t"] += 1.0 / RECORD_HZ
                if ep["next_record_t"] < self.sim_t:
                    ep["next_record_t"] = self.sim_t + 1.0 / RECORD_HZ

        # ---------------- force feedback
        f_world = self.haptics.compute(self.hand_target, arm.tcp_pose_actual(), engaged,
                                       gripper_closed=self.grip_target[a] < 0.5)
        self.device.set_force(self.mapper.R.T @ f_world)
        self.device.enable_force(engaged)

        # ---------------- success
        try:
            succ = bool(self.env.check_success())
        except Exception:
            succ = False
        self._status_now = (engaged, succ, f_world)
        if not (succ and ep["recording"]):
            ep["success_since"] = None
        elif ep["success_since"] is None:
            ep["success_since"] = self.sim_t
        elif self.sim_t - ep["success_since"] >= SUCCESS_HOLD_S:
            return "save_success"
        return None

    # ---------------------------------------------------------------- main loop
    def run(self):
        seeds = self.bridge.saved_seeds()
        self._start_worker()
        self.device.start()
        try:
            self._new_episode(max(seeds) + 1 if seeds else 0)
            tick = SUBSTEPS * self.dt
            realtime = not hasattr(self.device, "advance")   # the test device runs as fast as possible
            last_render = 0.0
            while True:
                t0 = time.perf_counter()
                if not realtime:
                    self.device.advance(tick)
                result = self.step()
                engaged = self._status_now[0]
                if engaged:
                    self._last_engaged_t = t0
                self._render_pause.value = int(t0 - self._last_engaged_t < RENDER_PAUSE_HOLD_S)

                if self.viewer is not None and t0 - last_render >= 1.0 / VIEWER_FPS:
                    self.marker.update(self.arms[self.active_arm].tcp_pose_actual()[:3, 3])
                    self.env._update_render()
                    self.viewer.render()
                    last_render = t0
                    if getattr(self.viewer, "closed", False):
                        result = "quit"
                result = self._handle_keys(self._poll_keys()) or result
                self._poll_worker()

                if result in ("save", "save_success"):
                    self.device.enable_force(False)
                    if self._save(success=result == "save_success" or self.ep["success_since"] is not None):
                        self._new_episode(self.ep["seed"] + 1)
                elif result == "discard":
                    self.device.enable_force(False)
                    print("[teleop] episode discarded")
                    self._close_env()
                    self._new_episode(self.ep["seed"] + 1)
                elif result == "quit" or getattr(self.device, "done", False):
                    break

                elapsed = time.perf_counter() - t0
                if realtime and elapsed < tick:
                    time.sleep(tick - elapsed)
        except KeyboardInterrupt:
            print("\n[teleop] interrupted")
        finally:
            self.device.stop()
            if self.viewer is not None:
                self.viewer.close()
            self._stop_worker()
            print(f"[teleop] done. saved {self.saved_count} episode(s) this session.")


def main():
    ap = argparse.ArgumentParser(description="Touch X teleoperation data collection for RoboTwin")
    ap.add_argument("task", help="RoboTwin task name, e.g. beat_block_hammer")
    ap.add_argument("--config", default=DEFAULT_CONFIG)
    args = ap.parse_args()

    from .touch_device import TouchDevice

    TeleopApp(load_config(args.config), args.task, TouchDevice()).run()


if __name__ == "__main__":
    main()
