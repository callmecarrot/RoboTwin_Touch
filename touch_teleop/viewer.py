"""Live SAPIEN viewer: first-person view through the head camera, task panel, active-arm marker.

Nothing here reaches the recorded data: the data cameras are ray-traced later in a separate
process that rebuilds the scene without the marker.
"""
import numpy as np
import sapien
from sapien import internal_renderer as R
from sapien.utils import Viewer
from sapien.utils.viewer.control_window import ControlWindow
from sapien.utils.viewer.plugin import Plugin

RESOLUTION = (1440, 960)   # 3:2, a bit wider than cam_head (4:3) to fit both grippers


class _HiddenControlWindow(ControlWindow):
    """SAPIEN's camera controller (mouse orbit/pan/zoom) without its debug panel."""

    def get_ui_windows(self):
        return []


class _TaskHUD(Plugin):
    def __init__(self, lines_fn):
        self.lines_fn = lines_fn      # () -> list[str]
        self.ui_window = None

    def get_ui_windows(self):
        if self.ui_window is None:
            self.ui_window = R.UIWindow().Label("Task").Pos(10, 10).Size(760, 175)
        self.ui_window.remove_children()
        try:
            lines = self.lines_fn()
        except Exception as e:  # never break rendering
            lines = [f"(hud error: {e})"]
        for line in lines:
            self.ui_window.append(R.UIDisplayText().Text(line))
        return [self.ui_window]

    def close(self):
        self.ui_window = None


def create_viewer(hud_lines_fn) -> Viewer:
    viewer = Viewer(resolutions=RESOLUTION, plugins=[_HiddenControlWindow(), _TaskHUD(hud_lines_fn)])
    for p in viewer.plugins:
        if hasattr(p, "move_speed"):            # WASD would fly the camera; 's' is ours
            p.move_speed = 0.0
        if hasattr(p, "show_camera_linesets"):  # hide the orange camera frustums
            p.show_camera_linesets = False
    return viewer


def look_through_head_camera(viewer, env, fovy_deg):
    """Viewer camera at RoboTwin's head camera pose (cam_head), with a wider vertical FOV."""
    cams = env.cameras
    cam = cams.static_camera_list[cams.head_camera_id]
    viewer.window.set_camera_parameters(0.05, 100.0, float(np.deg2rad(fovy_deg)))
    viewer.set_camera_pose(cam.entity.pose)
    for p in viewer.plugins:
        if hasattr(p, "_sync_fps_camera_controller"):   # keep mouse control from jumping
            p._sync_fps_camera_controller()


_Q_X_TO_Z = [0.70710678, 0.0, -0.70710678, 0.0]   # SAPIEN cylinders run along x; turn them to z


def _visual_entity(scene, shape, name):
    e = sapien.Entity()
    e.set_name(name)
    rb = sapien.render.RenderBodyComponent()
    rb.attach(shape)
    e.add_component(rb)
    scene.add_entity(e)
    return e


class ArmMarker:
    """Active arm: a glowing ball above the gripper, a drop line and a "shadow" disc on the table
    straight below the TCP (helps judge depth from the head view). Render-only, no physics."""

    def __init__(self, scene, table_z, color=(0.1, 1.0, 0.25), ball_height=0.05, line_len=0.8):
        mat = sapien.render.RenderMaterial(base_color=[*color, 1.0], emission=[*color, 1.0])
        dim = sapien.render.RenderMaterial(base_color=[*color, 1.0], emission=[c * 0.6 for c in color] + [1.0])
        self.table_z, self.h, self.L = float(table_z), ball_height, line_len
        self.ball = _visual_entity(scene, sapien.render.RenderShapeSphere(0.010, mat), "_teleop_marker_ball")
        self.line = _visual_entity(scene, sapien.render.RenderShapeCylinder(0.0015, line_len / 2, dim),
                                   "_teleop_marker_line")
        self.disc = _visual_entity(scene, sapien.render.RenderShapeCylinder(0.012, 0.0006, dim),
                                   "_teleop_marker_disc")

    def update(self, tcp_p):
        top = np.asarray(tcp_p, dtype=float) + [0.0, 0.0, self.h]
        self.ball.set_pose(sapien.Pose(top))
        # the line hangs from the ball; the part below the table top is hidden by the table
        self.line.set_pose(sapien.Pose([top[0], top[1], top[2] - self.L / 2], _Q_X_TO_Z))
        self.disc.set_pose(sapien.Pose([top[0], top[1], self.table_z + 0.0012], _Q_X_TO_Z))
