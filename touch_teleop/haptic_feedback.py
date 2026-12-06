"""Force feedback computed from the simulation, in the world frame.

  * coupling: spring between where the operator's hand points and where the simulated TCP is.
    Felt whenever the robot cannot follow: blocked by the table / an object, joint limits, IK limits.
  * contact: net contact force on the active gripper (PhysX contact impulses), low-pass filtered.
  * weight: while the active gripper holds an object off its support, a downward force for the
    object's weight. RoboTwin makes many objects nearly massless (the hammer is 1 g), so the mass is
    estimated as collision volume x density. The simulation itself is untouched.
"""
import numpy as np
import sapien

COUPLING_DEADBAND = 0.004   # m, ignore tracking errors below this
LAG_RELIEF_SPEED = 0.15     # m/s; the spring fades while the TCP still moves towards the target this
                            # fast (plain tracking lag), so free motion does not feel sticky
CONTACT_FILTER = 0.3        # low-pass factor per control tick
GRASP_DELAY = 0.1           # s of stable grasp before the weight is applied
WEIGHT_RAMP_TAU = 0.15      # s, weight ramp in/out


class HapticFeedback:
    def __init__(self, scene, robot_link_names, max_force, coupling_stiffness, contact_gain,
                 weight_density, weight_gain, weight_max):
        self.scene = scene
        self.robot_link_names = set(robot_link_names)   # robot contacts never count as "support"
        self.max_force, self.k = max_force, coupling_stiffness
        self.contact_gain = contact_gain
        self.density, self.weight_gain, self.weight_max = weight_density, weight_gain, weight_max
        self._contact_f = np.zeros(3)
        self._acc_impulse = np.zeros(3)
        self._acc_time = 0.0
        self._prev_tcp = None
        self._fingers = {}          # entity -> finger links touching it (this tick)
        self._supported = set()     # entities touching something other than the active gripper
        self._mass_cache = {}
        self._grasp_t = 0.0
        self._weight = 0.0          # current (ramped) weight magnitude, N
        self.grasped = None         # entity currently treated as held

    def accumulate_contacts(self, gripper_links: set, finger_links: set, dt: float):
        """Call after every physics step."""
        for c in self.scene.get_contacts():
            e0, e1 = c.bodies[0].entity, c.bodies[1].entity
            n0 = e0.name if e0 is not None else ""
            n1 = e1.name if e1 is not None else ""
            in0, in1 = n0 in gripper_links, n1 in gripper_links
            if in0 == in1:
                if not in0:   # two non-gripper bodies touching: the non-robot ones are supported
                    if n1 not in self.robot_link_names:
                        self._supported.add(e0)
                    if n0 not in self.robot_link_names:
                        self._supported.add(e1)
                continue
            other, link = (e1, n0) if in0 else (e0, n1)
            if link in finger_links:
                self._fingers.setdefault(other, set()).add(link)
            s = sum((np.asarray(pt.impulse) for pt in c.points), np.zeros(3))
            self._acc_impulse += s if in0 else -s   # PhysX reports the impulse on bodies[0]
        self._acc_time += dt

    def object_mass(self, entity) -> float:
        if entity not in self._mass_cache:
            body = next((c for c in entity.get_components()
                         if isinstance(c, sapien.physx.PhysxRigidDynamicComponent)), None)
            self._mass_cache[entity] = self.density * collision_volume(body) if body is not None else 0.0
        return self._mass_cache[entity]

    def _update_weight(self, gripper_closed: bool, dt: float) -> float:
        held = None
        if gripper_closed:
            held = next((e for e, f in self._fingers.items() if len(f) >= 2 and e not in self._supported), None)
        self._grasp_t = self._grasp_t + dt if (held is not None and held is self.grasped) else \
            (dt if held is not None else 0.0)
        self.grasped = held
        target = 0.0
        if held is not None and self._grasp_t >= GRASP_DELAY:
            target = min(self.object_mass(held) * 9.81 * self.weight_gain, self.weight_max)
        self._weight += (target - self._weight) * min(1.0, dt / WEIGHT_RAMP_TAU)
        self._fingers.clear()
        self._supported.clear()
        return self._weight

    def compute(self, hand_target, tcp_actual, engaged: bool, gripper_closed: bool) -> np.ndarray:
        """World-frame force to render (N), once per control tick. Zero when not engaged."""
        tick = self._acc_time
        raw_contact = self._acc_impulse / tick if tick > 0 else np.zeros(3)
        self._acc_impulse[:] = 0
        self._acc_time = 0.0
        self._contact_f += CONTACT_FILTER * (raw_contact - self._contact_f)

        p = tcp_actual[:3, 3].copy()
        v = (p - self._prev_tcp) / tick if (self._prev_tcp is not None and tick > 0) else np.zeros(3)
        self._prev_tcp = p
        weight = self._update_weight(gripper_closed, tick)
        if not engaged:
            return np.zeros(3)

        f = self.contact_gain * self._contact_f + np.array([0.0, 0.0, -weight])
        e = p - hand_target[:3, 3]   # pulls the hand towards the real TCP
        n = np.linalg.norm(e)
        if n > COUPLING_DEADBAND:
            closing = float(np.dot(v, -e / n))   # TCP still catching up = lag, not a blockage
            f += self.k * e * (1 - COUPLING_DEADBAND / n) * np.clip(1.0 - closing / LAG_RELIEF_SPEED, 0.0, 1.0)
        m = np.linalg.norm(f)
        return f * (self.max_force / m) if m > self.max_force else f


def collision_volume(body) -> float:
    """Volume (m^3) of a rigid body's collision shapes (convex hulls of the meshes, primitives)."""
    from scipy.spatial import ConvexHull

    ph = sapien.physx
    v = 0.0
    for sh in body.get_collision_shapes():
        try:
            if isinstance(sh, ph.PhysxCollisionShapeConvexMesh):
                v += ConvexHull(np.asarray(sh.get_vertices()) * np.asarray(sh.get_scale())).volume
            elif isinstance(sh, ph.PhysxCollisionShapeBox):
                v += float(np.prod(2 * np.asarray(sh.half_size)))
            elif isinstance(sh, ph.PhysxCollisionShapeSphere):
                v += 4 / 3 * np.pi * sh.radius ** 3
            elif isinstance(sh, ph.PhysxCollisionShapeCapsule):
                v += np.pi * sh.radius ** 2 * 2 * sh.half_length + 4 / 3 * np.pi * sh.radius ** 3
            elif isinstance(sh, ph.PhysxCollisionShapeCylinder):
                v += np.pi * sh.radius ** 2 * 2 * sh.half_length
        except Exception:
            continue
    return v
