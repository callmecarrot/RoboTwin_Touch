"""Per-arm Cartesian control of a RoboTwin robot through SAPIEN's Pinocchio CLIK.

The controlled frame is RoboTwin's TCP (gripper centre, ``robot.get_*_tcp_pose``),
so recorded end poses mean the same thing as in scripted RoboTwin data.
"""
import numpy as np

from .transforms import list7_to_mat, mat_to_pose, pose_to_mat


class ArmController:
    def __init__(self, robot, arm: str):
        self.robot = robot
        self.arm = arm
        self.entity = robot.left_entity if arm == "left" else robot.right_entity
        self.arm_joints = robot.left_arm_joints if arm == "left" else robot.right_arm_joints
        self.gripper = robot.left_gripper if arm == "left" else robot.right_gripper
        self.ee_link = (robot.left_ee if arm == "left" else robot.right_ee).child_link

        self.links = self.entity.get_links()
        active = self.entity.get_active_joints()
        self.link_index = [l.get_name() for l in self.links].index(self.ee_link.get_name())
        self.arm_q_idx = np.array([active.index(j) for j in self.arm_joints])
        self.qmask = np.zeros(len(active), dtype=np.int32)
        self.qmask[self.arm_q_idx] = 1
        self.lower = np.array([j.get_limits()[0][0] for j in self.arm_joints])
        self.upper = np.array([j.get_limits()[0][1] for j in self.arm_joints])
        self.pin = self.entity.create_pinocchio_model()

        # Rigid offset ee_link -> TCP, measured once from RoboTwin's own TCP definition.
        self.T_link_tcp = np.linalg.inv(pose_to_mat(self.ee_link.entity_pose)) @ self.tcp_pose_actual()
        self.T_tcp_link = np.linalg.inv(self.T_link_tcp)

    def tcp_pose_actual(self) -> np.ndarray:
        pq = self.robot.get_left_tcp_pose() if self.arm == "left" else self.robot.get_right_tcp_pose()
        return list7_to_mat(pq)

    def drive_targets(self) -> np.ndarray:
        return np.array([j.get_drive_target()[0] for j in self.arm_joints], dtype=np.float64)

    def _full_q(self, q_arm):
        q = np.asarray(self.entity.get_qpos(), dtype=np.float64).copy()
        q[self.arm_q_idx] = q_arm
        return q

    def tcp_pose_of_targets(self, q_arm=None) -> np.ndarray:
        """World TCP pose with the arm joints at q_arm (default: the current drive targets)."""
        self.pin.compute_forward_kinematics(self._full_q(self.drive_targets() if q_arm is None else q_arm))
        return pose_to_mat(self.entity.root_pose) @ pose_to_mat(self.pin.get_link_pose(self.link_index)) \
            @ self.T_link_tcp

    def solve_ik(self, T_world_tcp: np.ndarray, q_seed_arm: np.ndarray) -> np.ndarray:
        """Arm joint solution (clipped to limits) for a world TCP pose. Not necessarily converged."""
        T_base_link = np.linalg.inv(pose_to_mat(self.entity.root_pose)) @ T_world_tcp @ self.T_tcp_link
        q, _, _ = self.pin.compute_inverse_kinematics(
            self.link_index, mat_to_pose(T_base_link), initial_qpos=self._full_q(q_seed_arm),
            active_qmask=self.qmask, eps=1e-4, max_iterations=60, dt=0.5, damp=1e-4)
        return np.clip(np.asarray(q)[self.arm_q_idx], self.lower, self.upper)

    def min_singular_value(self, q_arm: np.ndarray) -> float:
        """Smallest singular value of the 6x6 end-effector Jacobian. Drops towards 0 at singularities:
        elbow fully stretched, wrist axes aligned, TCP over the base axis."""
        J = np.asarray(self.pin.compute_single_link_local_jacobian(self._full_q(q_arm), self.link_index))
        return float(np.linalg.svd(J[:, self.arm_q_idx], compute_uv=False)[-1])

    def finger_links(self) -> set:
        """Moving finger links (a grasp = an object touched by two of them)."""
        return {g[0].child_link.get_name() for g in self.gripper}

    def contact_links(self) -> set:
        """Links whose contacts are fed back as force: the ee link and everything below it, except cameras."""
        names = {self.ee_link.get_name()} | self.finger_links()
        changed = True
        while changed:
            changed = False
            for l in self.links:
                j = l.get_joint()
                if (j is not None and j.parent_link is not None and j.parent_link.get_name() in names
                        and l.get_name() not in names and "camera" not in l.get_name()):
                    names.add(l.get_name())
                    changed = True
        return names
