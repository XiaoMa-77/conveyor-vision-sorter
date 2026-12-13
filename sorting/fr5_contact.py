"""Measured bilateral contact forces and free-body grip retention checks.

No equality constraints, position overrides or externally applied fruit forces
are used after transport ownership passes from the belt to the fingers.
"""

from .fr5_sim import mujoco, np


def normal_forces(model, data, fingers, item_geom):
    """Sum compressive forces only for actual finger/object contacts."""
    result = [0.0] * len(fingers)
    wrench = np.zeros(6)
    for index, (a, b) in enumerate(data.contact.geom):
        if item_geom not in (a, b):
            continue
        other = int(a if b == item_geom else b)
        if other in fingers:
            mujoco.mj_contactForce(model, data, index, wrench)
            result[fingers.index(other)] += max(0.0, float(wrench[0]))
    return result


class ContactGrip:
    def __init__(self, model):
        self.model = model
        self.fingers = [model.geom(f"finger_visual_{i}").id for i in range(2)]
        self.initial_offset = None
        self.start_height = None
        self.no_contact_since = None
        self.lift_verified = False
        self.max_slip = 0.0
        self.record = None

    def forces(self, data, item):
        item_geom = self.model.geom(item.name+"_geom").id
        return normal_forces(self.model, data, self.fingers, item_geom)

    def begin(self, data, item, tcp, position, record):
        forces = self.forces(data, item)
        if min(forces) < 0.05:
            return False
        self.initial_offset = (position-tcp).copy()
        self.start_height = float(position[2])
        self.lift_verified = False
        self.max_slip = 0.0
        self.no_contact_since = None
        self.record = record
        record.update({"mode": "contact", "normal_forces_at_capture_n": forces.copy(),
                       "lift_verified": False, "max_relative_slip_mm": 0.0})
        return True

    def update(self, data, item, tcp, position):
        forces = self.forces(data, item)
        slip = float(np.linalg.norm(position-tcp-self.initial_offset))
        self.max_slip = max(self.max_slip, slip)
        self.record["max_relative_slip_mm"] = round(self.max_slip*1000, 3)
        self.record["last_normal_forces_n"] = [round(v, 4) for v in forces]
        if min(forces) < 0.02:
            if self.no_contact_since is None:
                self.no_contact_since = data.time
        else:
            self.no_contact_since = None
        if slip > 0.035 or (self.no_contact_since is not None and data.time-self.no_contact_since > 0.12):
            raise RuntimeError("Contact grasp lost: fruit slipped or bilateral contact disappeared")
        if not self.lift_verified and position[2] > self.start_height+0.06 and min(forces) > 0.02:
            self.lift_verified = True
            self.record["lift_verified"] = True
            self.record["lift_verified_at"] = round(data.time, 3)
