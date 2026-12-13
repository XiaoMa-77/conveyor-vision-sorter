"""Damped least-squares IK, evaluated on scratch data, in meters/radians."""

from .fr5_sim import mujoco, np


class IKError(RuntimeError):
    pass


class CartesianIK:
    def __init__(self, model, *, rotation=None, tolerance_m=0.0007):
        self.model = model
        self.scratch = mujoco.MjData(model)
        self.site_id = model.site("tcp").id
        self.lower = model.jnt_range[:6, 0] + 0.002
        self.upper = model.jnt_range[:6, 1] - 0.002
        self.jacp = np.zeros((3, model.nv))
        self.jacr = np.zeros((3, model.nv))
        self.rotation = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]]
                                 if rotation is None else rotation, dtype=float)
        if (self.rotation.shape != (3, 3) or not np.isfinite(self.rotation).all()
                or not np.allclose(self.rotation.T @ self.rotation, np.eye(3))
                or not np.isclose(np.linalg.det(self.rotation), 1.0)
                or not 0 < tolerance_m <= .001):
            raise ValueError("proper TCP rotation and positive sub-mm tolerance required")
        self.tolerance_m = tolerance_m

    def solve(self, position, seed, qpos=None):
        position = np.asarray(position, dtype=float)
        if position.shape != (3,) or not np.isfinite(position).all():
            raise IKError("TCP position must contain three finite meter values")
        if qpos is not None:
            self.scratch.qpos[:] = qpos
        seed = np.asarray(seed, dtype=float)
        if seed.shape != (6,) or not np.isfinite(seed).all():
            raise IKError("IK seed must contain six finite joint angles")
        q = np.clip(seed, self.lower, self.upper)
        for _ in range(60):
            self.scratch.qpos[:6] = q
            mujoco.mj_kinematics(self.model, self.scratch)
            mujoco.mj_comPos(self.model, self.scratch)
            delta = position-self.scratch.site_xpos[self.site_id]
            rotation = self.scratch.site_xmat[self.site_id].reshape(3, 3)
            angle = 0.5*sum(np.cross(rotation[:, i], self.rotation[:, i]) for i in range(3))
            if np.linalg.norm(delta) < self.tolerance_m and np.linalg.norm(rotation-self.rotation) < 0.015:
                return q.copy()
            mujoco.mj_jacSite(self.model, self.scratch, self.jacp, self.jacr, self.site_id)
            jac = np.vstack((self.jacp[:, :6], 0.25*self.jacr[:, :6]))
            error = np.concatenate((delta, 0.25*angle))
            dq = jac.T @ np.linalg.solve(jac@jac.T+0.0001*np.eye(6), error)
            q = np.clip(q+np.clip(dq, -0.12, 0.12), self.lower, self.upper)
        raise IKError(f"Unreachable TCP target {position.round(4).tolist()}")
