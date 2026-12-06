"""Small SE(3) helpers (numpy, 4x4 homogeneous matrices)."""
import numpy as np
import sapien
import transforms3d as t3d


def pose_to_mat(pose: sapien.Pose) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = t3d.quaternions.quat2mat(pose.q)
    T[:3, 3] = pose.p
    return T


def mat_to_pose(T: np.ndarray) -> sapien.Pose:
    return sapien.Pose(T[:3, 3].copy(), t3d.quaternions.mat2quat(T[:3, :3]))


def list7_to_mat(pq) -> np.ndarray:
    """[x, y, z, qw, qx, qy, qz] -> 4x4"""
    T = np.eye(4)
    T[:3, 3] = pq[:3]
    T[:3, :3] = t3d.quaternions.quat2mat(pq[3:7])
    return T


def orthonormalize(R: np.ndarray) -> np.ndarray:
    u, _, vt = np.linalg.svd(R)
    Rn = u @ vt
    if np.linalg.det(Rn) < 0:
        u[:, -1] *= -1
        Rn = u @ vt
    return Rn


def rotvec_from_mat(R: np.ndarray) -> np.ndarray:
    axis, angle = t3d.axangles.mat2axangle(orthonormalize(R), unit_thresh=1e-5)
    return np.asarray(axis) * angle


def mat_from_rotvec(v: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(v))
    if angle < 1e-12:
        return np.eye(3)
    return t3d.axangles.axangle2mat(v / angle, angle)


def limit_step(T_from: np.ndarray, T_to: np.ndarray, max_lin: float, max_ang: float) -> np.ndarray:
    """Move from T_from towards T_to by at most max_lin metres and max_ang radians."""
    out = np.eye(4)
    d = T_to[:3, 3] - T_from[:3, 3]
    n = np.linalg.norm(d)
    out[:3, 3] = T_from[:3, 3] + (d if n <= max_lin else d * (max_lin / n))
    dR = T_to[:3, :3] @ T_from[:3, :3].T
    rv = rotvec_from_mat(dR)
    a = np.linalg.norm(rv)
    if a > max_ang:
        rv = rv * (max_ang / a)
    out[:3, :3] = orthonormalize(mat_from_rotvec(rv) @ T_from[:3, :3])
    return out
