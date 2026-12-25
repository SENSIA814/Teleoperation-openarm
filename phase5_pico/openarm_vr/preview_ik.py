"""The 2.0 PC's bounded Cartesian solver, using V1.0's link7 and active URDF."""
from dataclasses import dataclass

import numpy as np
import pinocchio as pin
from scipy.linalg import solve


@dataclass
class _Arm:
    names: tuple
    frame: int
    q_indices: np.ndarray
    v_indices: np.ndarray
    lower: np.ndarray
    upper: np.ndarray


# Scale angular residuals into metres before balancing translation and rotation.
_ORIENTATION_WEIGHT = 0.15
_DAMPING = 0.008
_MAX_JOINT_UPDATE = 0.18  # rad per IK update; the live controller also bounds its output.


class PreviewIK:
    def __init__(self, xml):
        self.model = pin.buildModelFromXML(xml, True)
        self.data = self.model.createData()
        self.arms = {}
        self.bounds = {}
        for side in ('left', 'right'):
            names = tuple(f'openarm_{side}_joint{i}' for i in range(1, 8))
            tip = f'openarm_{side}_link7'
            if not self.model.existFrame(tip) or not all(self.model.existJointName(n) for n in names):
                raise ValueError(f'V1.0 模型缺少 {side} 的关节或 link7')
            joints = [self.model.joints[self.model.getJointId(n)] for n in names]
            if any(j.nq != 1 or j.nv != 1 for j in joints):
                raise ValueError('V1.0 示教和遥操均需要单自由度关节')
            for n, j in zip(names, joints):
                self.bounds[n] = (float(self.model.lowerPositionLimit[j.idx_q]),
                                  float(self.model.upperPositionLimit[j.idx_q]))
            self.arms[side] = _Arm(
                names, self.model.getFrameId(tip),
                np.array([j.idx_q for j in joints]), np.array([j.idx_v for j in joints]),
                np.array([self.bounds[n][0] for n in names]),
                np.array([self.bounds[n][1] for n in names]),
            )

    def fk(self, side, positions):
        arm = self.arms[side]
        q = pin.neutral(self.model)
        q[arm.q_indices] = [positions[n] for n in arm.names]
        pin.forwardKinematics(self.model, self.data, q)
        return pin.updateFramePlacement(self.model, self.data, arm.frame).copy()

    def _residual(self, q, frame, goal):
        pin.forwardKinematics(self.model, self.data, q)
        tip = pin.updateFramePlacement(self.model, self.data, frame)
        rotation_error = goal.rotation @ tip.rotation.T
        error = np.concatenate((goal.translation - tip.translation,
                                _ORIENTATION_WEIGHT * pin.log3(rotation_error)))
        return error, rotation_error

    def solve(self, side, pose, base):
        """Return the best nearby pose for this update, starting from accepted joints."""
        arm = self.arms[side]
        q = pin.neutral(self.model)
        # Both chains start at a fixed base. Fingers are downstream of the tip.
        angles = np.array([base[n] for n in arm.names], dtype=float)
        if not np.all(np.isfinite(angles)):
            raise ValueError('随动逆解的起始角度无效')
        # An encoder can start outside the nominal command interval. Keep the
        # measured pose feasible and only permit that joint to hold or return.
        lower = np.maximum(np.minimum(arm.lower, angles), angles - _MAX_JOINT_UPDATE)
        upper = np.minimum(np.maximum(arm.upper, angles), angles + _MAX_JOINT_UPDATE)
        q[arm.q_indices] = angles
        error, rotation_error = self._residual(q, arm.frame, pose)
        for _ in range(6):
            cost = error @ error
            if cost < 1e-10:
                break
            jacobian = pin.computeFrameJacobian(
                self.model, self.data, q, arm.frame, pin.LOCAL_WORLD_ALIGNED
            )[:, arm.v_indices]
            jacobian[3:] = _ORIENTATION_WEIGHT * pin.Jlog3(rotation_error) @ jacobian[3:]
            # Fix saturated joints that would move farther out. Remaining joints
            # can still contribute to a reachable component of the hand motion.
            free = np.ones(len(angles), dtype=bool)
            step = np.zeros_like(angles)
            for _ in range(len(angles)):
                columns = jacobian[:, free]
                normal = columns.T @ columns
                normal.flat[::len(normal) + 1] += _DAMPING ** 2
                step[free] = solve(normal, columns.T @ error, assume_a='pos', check_finite=False)
                blocked = ((angles <= lower + 1e-8) & (step < 0)) | ((angles >= upper - 1e-8) & (step > 0))
                if not np.any(blocked):
                    break
                step[blocked] = 0
                free[blocked] = False
                if not np.any(free):
                    break
            # Backtracking ensures an unreachable goal never commits a worse
            # weighted pose or triggers a random jump to another IK branch.
            for scale in (1.0, 0.5, 0.25, 0.125):
                trial = np.clip(angles + scale * step, lower, upper)
                q[arm.q_indices] = trial
                next_error, next_rotation = self._residual(q, arm.frame, pose)
                if next_error @ next_error < cost - 1e-13:
                    angles, error, rotation_error = trial, next_error, next_rotation
                    break
            else:
                break
        return dict(zip(arm.names, angles.tolist()))
