"""Antioch scenario for the load replay experiment on an Isaac Sim articulation."""

from math import cos, isfinite, sin
from pathlib import Path

import antioch

from sim.load_replay import (
    ARM_DEPTH, ARM_LENGTH, ARM_MASS, COM_INERTIA, DT, SINGLE_HINGE, TETHER_RADIUS,
    Mechanics, experiment, write_results,
)

ROOT = "/World/LoadTester"
HINGE_HEIGHT = 0.24
EXCAVATOR = "/World/Excavator"
EXCAVATOR_ASSET = Path(__file__).resolve().parents[1] / "digital_twin/assets/rc_excavator.usda"


def author_fixture(stage):
    from pxr import Gf, UsdGeom, UsdPhysics

    def paint(shape, color):
        shape.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    def block(path, center, size, color):
        box = UsdGeom.Cube.Define(stage, path)
        box.CreateSizeAttr(1.0)
        box.AddTranslateOp().Set(Gf.Vec3d(*center))
        box.AddScaleOp().Set(Gf.Vec3f(*size))
        paint(box, color)

    root = UsdGeom.Xform.Define(stage, ROOT)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    base_path = f"{ROOT}/Base"
    base = UsdGeom.Xform.Define(stage, base_path)
    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    UsdPhysics.MassAPI.Apply(base.GetPrim()).CreateMassAttr(1.0)
    block(f"{base_path}/Foot", (0, 0, 0.035), (0.30, 0.22, 0.07), (0.11, 0.14, 0.18))
    block(f"{base_path}/Pedestal", (0, 0, 0.14), (0.10, 0.125, 0.21), (0.15, 0.22, 0.29))

    anchor = UsdPhysics.FixedJoint.Define(stage, f"{ROOT}/Anchor")
    anchor.CreateBody1Rel().SetTargets([base.GetPath()])

    boom_path = f"{ROOT}/Boom"
    boom = UsdGeom.Xform.Define(stage, boom_path)
    boom.AddTranslateOp().Set(Gf.Vec3d(0, 0, HINGE_HEIGHT))
    UsdPhysics.RigidBodyAPI.Apply(boom.GetPrim())
    mass = UsdPhysics.MassAPI.Apply(boom.GetPrim())
    mass.CreateMassAttr(ARM_MASS)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(ARM_LENGTH / 2, 0, 0))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(ARM_MASS * ARM_DEPTH**2 / 6, COM_INERTIA, COM_INERTIA))
    block(f"{boom_path}/Link", (ARM_LENGTH / 2, 0, 0), (ARM_LENGTH, ARM_DEPTH, ARM_DEPTH), (0.95, 0.59, 0.09))
    block(f"{boom_path}/TetherMount", (TETHER_RADIUS, 0, 0), (0.025, 0.055, 0.055), (0.77, 0.20, 0.10))

    hinge = UsdPhysics.RevoluteJoint.Define(stage, f"{ROOT}/BoomHinge")
    hinge.CreateBody0Rel().SetTargets([base.GetPath()])
    hinge.CreateBody1Rel().SetTargets([boom.GetPath()])
    hinge.CreateLocalPos0Attr(Gf.Vec3f(0, 0, HINGE_HEIGHT))
    hinge.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    hinge.CreateAxisAttr("Y")
    hinge.CreateLowerLimitAttr(-75)
    hinge.CreateUpperLimitAttr(75)


def author_excavator(stage):
    from pxr import UsdGeom, UsdPhysics

    root = UsdGeom.Xform.Define(stage, EXCAVATOR)
    if not EXCAVATOR_ASSET.is_file() or not root.GetPrim().GetReferences().AddReference(str(EXCAVATOR_ASSET)):
        raise RuntimeError(f"Could not load the synced excavator asset at {EXCAVATOR_ASSET}")
    boom = stage.GetPrimAtPath(f"{EXCAVATOR}/boom")
    marker = stage.GetPrimAtPath(f"{EXCAVATOR}/boom/tether_mount")
    if not boom or not marker or not root.GetPrim().HasAPI(UsdPhysics.ArticulationRootAPI):
        raise RuntimeError("The excavator asset is missing its boom, tether mount or articulation root")

    # The three untouched axes hold the pose for a single-axis pull test.
    for name in ("slew", "boom_pitch", "stick_pitch", "bucket_curl"):
        joint = stage.GetPrimAtPath(f"{EXCAVATOR}/Joints/{name}")
        drive = UsdPhysics.DriveAPI.Get(joint, "angular")
        drive.GetStiffnessAttr().Set(0.0 if name == "boom_pitch" else 0.20)
        drive.GetDampingAttr().Set(0.0 if name == "boom_pitch" else 0.006)

    # Reduce the neutral held boom, stick and bucket to one effective hinge.
    transforms = UsdGeom.XformCache()
    boom_world = transforms.GetLocalToWorldTransform(boom)
    world_to_boom = boom_world.GetInverse()
    inertia = moment_x = moment_z = 0.0
    for name in ("boom", "stick", "bucket"):
        link = stage.GetPrimAtPath(f"{EXCAVATOR}/{name}")
        mass_api = UsdPhysics.MassAPI(link)
        mass = mass_api.GetMassAttr().Get()
        world_center = transforms.GetLocalToWorldTransform(link).Transform(mass_api.GetCenterOfMassAttr().Get())
        x, _, z = world_to_boom.Transform(world_center)
        inertia += mass_api.GetDiagonalInertiaAttr().Get()[1] + mass * (x*x + z*z)
        moment_x += mass*x
        moment_z += mass*z
    tether_world = transforms.GetLocalToWorldTransform(marker).ExtractTranslation()
    tether_x, tether_y, tether_z = world_to_boom.Transform(tether_world)
    return Mechanics(inertia, moment_x, moment_z, tether_x, tether_z), boom_world.ExtractTranslation(), tether_y


def author_force_marker(stage, mechanics, pivot, tether_y=0):
    from pxr import Gf, UsdGeom, UsdLux

    UsdLux.DomeLight.Define(stage, "/World/LoadTesterLight").CreateIntensityAttr(1100)

    # This cylinder depicts the applied force direction. Joint effort supplies its torque.
    marker = UsdGeom.Cylinder.Define(stage, "/World/AppliedPull")
    marker.CreateAxisAttr("Z")
    marker.CreateRadiusAttr(0.003)
    length = marker.CreateHeightAttr(0.01)
    position = marker.AddTranslateOp()
    visible = marker.CreateVisibilityAttr("invisible")
    marker.CreateDisplayColorAttr([Gf.Vec3f(0.88, 0.16, 0.10)])

    def show_pull(angle, force_n):
        visible.Set("inherited" if force_n > 0.001 else "invisible")
        height = min(0.16, 0.02 + force_n * 0.15)
        length.Set(height)
        x = pivot[0] + mechanics.tether_x * cos(angle) - mechanics.tether_z * sin(angle)
        z = pivot[2] + mechanics.tether_x * sin(angle) + mechanics.tether_z * cos(angle)
        position.Set(Gf.Vec3d(x, pivot[1] + tether_y, z - height / 2))

    return show_pull


class IsaacPlant:
    def __init__(self, world, robot, run, show_pull, render, joint_index=0):
        self.world = world
        self.robot = robot
        self.run = run
        self.show_pull = show_pull
        self.render = render
        self.joint_index = joint_index
        self.neutral_pose = [[0.0] * robot.num_dofs]
        self.replay_number = 0

    def reset(self):
        self.replay_number += 1
        print(f"Starting physics replay {self.replay_number}", flush=True)
        self.robot.set_dof_positions(self.neutral_pose)
        self.robot.set_dof_velocities(self.neutral_pose)
        self.tick = 0

    def state(self):
        # USD's +Y axis rotates +X down. Experiment angles are positive up.
        return (-float(self.robot.get_dof_positions().numpy()[0, self.joint_index]),
                -float(self.robot.get_dof_velocities().numpy()[0, self.joint_index]))

    def step(self, applied_nm, *, angle, force_n):
        self.run.raise_if_cancelled()
        render = self.render and self.tick % 4 == 0
        if render:
            self.show_pull(angle, force_n)
        self.robot.set_dof_efforts([[-applied_nm]], dof_indices=[self.joint_index])
        self.world.step(render=render)
        self.tick += 1


def run_replay(run, render, excavator):
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.utils.viewports import set_camera_view

    world = antioch.world()
    world.scene.add_ground_plane()
    stage = antioch.stage()
    if excavator:
        print("Loading the RC excavator articulation", flush=True)
        mechanics, pivot, tether_y = author_excavator(stage)
    else:
        print("Authoring the single-hinge fixture", flush=True)
        author_fixture(stage)
        mechanics, pivot, tether_y = SINGLE_HINGE, (0, 0, HINGE_HEIGHT), 0
    show_pull = author_force_marker(stage, mechanics, pivot, tether_y)
    print("Initializing the Isaac articulation", flush=True)
    world.reset()
    if render:
        set_camera_view(eye=[0.48, -0.83, 0.48], target=[0.12, 0, 0.23])

    robot = Articulation(EXCAVATOR if excavator else ROOT)
    if excavator:
        expected = {"slew", "boom_pitch", "stick_pitch", "bucket_curl"}
        if set(robot.dof_names) != expected:
            raise ValueError(f"Expected four named excavator joints, found {robot.dof_names}")
        index = list(robot.dof_names).index("boom_pitch")
    else:
        if robot.num_dofs != 1:
            raise ValueError(f"Expected one hinge DOF, found {robot.num_dofs}")
        robot.switch_dof_control_mode("effort")
        index = 0
    plant = IsaacPlant(world, robot, run, show_pull, render, index)

    metrics, traces = experiment(plant, "isaac_sim_6.0.1_physx", mechanics=mechanics)
    metrics["fixture"] = "rc_excavator" if excavator else "single_hinge"
    output = Path("outputs/excavator-load-replay" if excavator else "outputs/load-replay")
    write_results(output, metrics, traces)
    run.add_artifact(output / "summary.json", description="Calibration and held-out evaluation metrics")
    run.add_artifact(output / "trajectories.csv", description="Force, target, and measured boom angles for each run")
    run.add_results(metrics)
    run.check("joint moves through physics", max(s.angle_deg for s in traces["held_out_reference"]) > 10)
    run.check("measurements finite", all(isfinite(s.angle_deg) for trace in traces.values() for s in trace))
    run.check("calibration improves held-out prediction",
              metrics["held_out_calibrated_rmse_deg"] < metrics["held_out_nominal_rmse_deg"])
    run.check("learned compensation beats nominal compensation on the loaded fixture",
              metrics["compensated_tracking_rmse_deg"] < metrics["nominal_compensated_tracking_rmse_deg"])


@antioch.scenario(
    tags=["load-replay", "training", "evaluation"],
    capture=False,
    config=antioch.SimulationConfig(physics_dt=DT, render_dt=DT, viewport_updates=True),
)
def load_replay(run: antioch.ScenarioRun, render: bool = False) -> None:
    run_replay(run, render, excavator=False)


@antioch.scenario(
    tags=["load-replay", "excavator", "evaluation"],
    capture=False,
    config=antioch.SimulationConfig(physics_dt=DT, render_dt=DT, viewport_updates=True),
)
def excavator_load_replay(run: antioch.ScenarioRun, render: bool = False) -> None:
    run_replay(run, render, excavator=True)
