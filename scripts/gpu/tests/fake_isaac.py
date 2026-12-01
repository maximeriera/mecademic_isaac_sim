"""Run run_job.py's Isaac Sim code paths (not the dry run) on the CPU, against fake omni/isaacsim modules.

The fake PhysX is a per-joint implicit PD drive plus gravity, built from the stage's USD inertials with the
same CPU model the runner uses (scene.joint_dynamics): each joint sees its own inertia and holding torque, the
other joints are uncoupled. It checks plumbing (API names, shapes, units, task logic), not dynamics accuracy.
Its tensor API follows omni.physics.tensors: per-rad gains, (1, n) arrays, generalized gravity forces that
counteract gravity.

Usage (what the test does): python fake_isaac.py --job <job> --out <dir> --only <ids>   (run_job.py arguments)
"""

import math
import sys
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
GPU = HERE.parent
sys.path[:0] = [str(GPU), str(GPU.parent / "checks")]

from pxr import Usd, UsdPhysics  # noqa: E402

STATE = {"stage": None, "art": None}


def mod(name, **kw):
    m = types.ModuleType(name)
    m.__dict__.update(kw)
    sys.modules[name] = m
    parent, _, child = name.rpartition(".")
    if parent and parent in sys.modules:
        setattr(sys.modules[parent], child, m)
    return m


class Art:
    count = 1

    def __init__(self, stage):
        from fk import UsdChain
        from scene import body_inertials
        self.stage = stage
        self.chain = UsdChain(None, "flange", stage=stage)
        self.dof_names = [j[0] for j in self.chain.movable]
        self.link_names = [p.GetName() for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        self.fixed_base = True
        self.shared_metatype = self
        self.inertials = body_inertials(stage)
        n = len(self.dof_names)
        self.q, self.qd, self.qt, self.qdt, self.tau = (np.zeros(n) for _ in range(5))
        self.lims = np.array([[lo, hi] for *_, lo, hi in self.chain.movable])
        self.K = np.zeros(n)
        self.D = np.zeros(n)
        for k, name in enumerate(self.dof_names):           # USD drive stiffness is per degree
            for p in stage.Traverse():
                if p.GetName() == name and p.HasAPI(UsdPhysics.DriveAPI, "angular"):
                    d = UsdPhysics.DriveAPI(p, "angular")
                    self.K[k] = (d.GetStiffnessAttr().Get() or 0.0) * 180 / math.pi
                    self.D[k] = (d.GetDampingAttr().Get() or 0.0) * 180 / math.pi
        bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        a = bodies[0].GetAttribute("physxRigidBody:disableGravity") if bodies else None
        self.gravity = not (a and a.Get())

    def _model(self):
        from scene import joint_dynamics
        d = joint_dynamics(self.chain, self.inertials, dict(zip(self.dof_names, self.q)))
        return (np.array([d[n]["inertia_kgm2"] for n in self.dof_names]),
                np.array([d[n]["hold_Nm"] for n in self.dof_names]))

    def step(self, dt):
        I, hold = self._model()
        I = np.maximum(I, 1e-9)
        ext = self.tau - (hold if self.gravity else 0.0)
        v = (self.qd + dt * (self.K * (self.qt - self.q) + self.D * self.qdt + ext) / I) / (
            1 + dt * self.D / I + dt * dt * self.K / I)
        self.qd = v
        self.q = np.clip(self.q + dt * v, self.lims[:, 0], self.lims[:, 1])

    # tensor API ---------------------------------------------------------------------------------------------
    def _row(self, x):
        return np.asarray(x, dtype=np.float32).reshape(1, -1)

    def get_dof_positions(self): return self._row(self.q)
    def get_dof_velocities(self): return self._row(self.qd)
    def get_dof_limits(self): return self.lims.reshape(1, -1, 2).astype(np.float32)
    def get_dof_stiffnesses(self): return self._row(self.K)
    def get_dof_dampings(self): return self._row(self.D)
    def get_masses(self): return self._row([1.0] * len(self.link_names))
    def get_dof_max_velocities(self): return self._row([1.0] * len(self.dof_names))
    def get_generalized_gravity_forces(self): return self._row(self._model()[1])
    def get_generalized_mass_matrices(self): return self._row(np.diag(self._model()[0]).ravel())

    def get_link_transforms(self):
        W = self.chain.body_poses(dict(zip(self.dof_names, self.q)))
        rows = []
        for name in self.link_names:
            M = next(m for path, m in W.items() if str(path).rsplit("/", 1)[-1] == name)
            rows.append(list(M[:3, 3]) + [0, 0, 0, 1])
        return np.array([rows], dtype=np.float32)

    def set_dof_positions(self, data, idx): self.q = np.asarray(data, float)[0].copy()
    def set_dof_velocities(self, data, idx): self.qd = np.asarray(data, float)[0].copy()
    def set_dof_position_targets(self, data, idx): self.qt = np.asarray(data, float)[0].copy()
    def set_dof_velocity_targets(self, data, idx): self.qdt = np.asarray(data, float)[0].copy()
    def set_dof_actuation_forces(self, data, idx): self.tau = np.asarray(data, float)[0].copy()
    def set_dof_stiffnesses(self, data, idx): self.K = np.asarray(data, float)[0].copy()
    def set_dof_dampings(self, data, idx): self.D = np.asarray(data, float)[0].copy()


class View:
    def set_subspace_roots(self, r): pass
    def invalidate(self): pass
    def update_articulations_kinematic(self): pass

    def create_articulation_view(self, path):
        STATE["art"] = Art(STATE["stage"])
        return STATE["art"]


class Physx:
    def force_load_physics_from_usd(self): pass
    def start_simulation(self): pass
    def reset_simulation(self): pass

    def update_simulation(self, dt, t):
        if STATE["art"] is not None:
            STATE["art"].step(dt)


class Sim:
    attached = 0
    def get_attached_stage(self): return Sim.attached
    def attach_stage(self, sid): Sim.attached = sid; return True
    def detach_stage(self): Sim.attached = 0


class Ctx:
    def new_stage(self): STATE["stage"], STATE["art"] = Usd.Stage.CreateInMemory(), None
    def get_stage(self): return STATE["stage"]
    def get_stage_id(self): return 1


class Settings:
    vals = {}
    def get(self, k): return Settings.vals.get(k)
    def set_bool(self, k, v): Settings.vals[k] = v


class TL:
    def play(self): pass
    def stop(self): pass


class SimulationApp:
    def __init__(self, config): pass
    def update(self): pass
    def close(self): pass


VIEWPORT = types.SimpleNamespace(updates_enabled=True)


class Annotator:
    """rgb annotator: a grey frame, with a dark block where the robot is when /World/Robot is visible."""
    def __init__(self): self.res = (64, 36)
    def attach(self, rps): self.res = rps[0].res
    def detach(self): pass

    def get_data(self):
        from pxr import UsdGeom
        w, h = self.res
        img = np.full((h, w, 4), 200, dtype=np.uint8)
        robot = STATE["stage"].GetPrimAtPath("/World/Robot")
        if UsdGeom.Imageable(robot).ComputeVisibility() != UsdGeom.Tokens.invisible:
            img[h // 4: 3 * h // 4, w // 3: 2 * w // 3, :3] = 40
        return img


class RenderProduct:
    def __init__(self, camera, res): self.res = res
    def destroy(self): pass


def replicator():
    ann = Annotator()
    return dict(create=types.SimpleNamespace(render_product=lambda cam, res: RenderProduct(cam, res)),
                AnnotatorRegistry=types.SimpleNamespace(get_annotator=lambda name: ann),
                orchestrator=types.SimpleNamespace(step=lambda rt_subframes=1: None,
                                                   set_capture_on_play=lambda v: None))


def install():
    mod("omni")
    mod("omni.kit")
    mod("omni.kit.viewport")
    mod("omni.kit.viewport.utility", get_active_viewport=lambda: VIEWPORT)
    mod("omni.usd", get_context=lambda: CTX)
    mod("omni.timeline", get_timeline_interface=lambda: TL())
    mod("omni.physx", get_physx_simulation_interface=lambda: Sim(), get_physx_interface=lambda: Physx())
    mod("omni.physics")
    mod("omni.physics.tensors", create_simulation_view=lambda backend, stage_id=None: View())
    mod("carb")
    mod("carb.settings", get_settings=lambda: Settings())
    mod("isaacsim", SimulationApp=SimulationApp)
    mod("omni.replicator")
    mod("omni.replicator.core", **replicator())


CTX = Ctx()

if __name__ == "__main__":
    install()
    import run_job
    run_job.main(sys.argv[1:])
