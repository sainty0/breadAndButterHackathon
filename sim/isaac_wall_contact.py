"""Drive the RC excavator's boom into a real PhysX wall and back off on contact."""

import csv
import json
from math import degrees, isfinite, radians
from pathlib import Path

import antioch

from sim.isaac_load_replay import EXCAVATOR, author_excavator
from sim.load_replay import DT, transition

WALL = "/World/ContactWall"
WALL_FACE_M = 0.343
WALL_THICKNESS_M = 0.025
START_ANGLE_DEG = -52.0
END_ANGLE_DEG = -4.0
APPROACH_S = 1.15
RETREAT_S = 0.75
CONTACT_THRESHOLD_NS = 0.00001


def author_wall(stage):
    from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics

    author_excavator(stage)
    drive = UsdPhysics.DriveAPI.Get(stage.GetPrimAtPath(f"{EXCAVATOR}/Joints/boom_pitch"), "angular")
    drive.GetStiffnessAttr().Set(0.080)
    drive.GetDampingAttr().Set(0.004)
    drive.GetMaxForceAttr().Set(0.34)
    drive.GetTargetPositionAttr().Set(START_ANGLE_DEG)

    wall = UsdGeom.Cube.Define(stage, WALL)
    wall.CreateSizeAttr(1.0)
    wall.AddTranslateOp().Set(Gf.Vec3d(WALL_FACE_M + WALL_THICKNESS_M / 2, 0, 0.162))
    wall.AddScaleOp().Set(Gf.Vec3f(WALL_THICKNESS_M, 0.22, 0.28))
    wall.CreateDisplayColorAttr([Gf.Vec3f(0.34, 0.48, 0.62)])
    UsdPhysics.CollisionAPI.Apply(wall.GetPrim())

    for link in ("boom", "stick", "bucket"):
        body = stage.GetPrimAtPath(f"{EXCAVATOR}/{link}")
        PhysxSchema.PhysxContactReportAPI.Apply(body).CreatePhysxContactReportThresholdAttr(0)
    UsdLux.DomeLight.Define(stage, "/World/TestLight").CreateIntensityAttr(1100)


class WallContacts:
    def __init__(self):
        self.impulse_ns = {}

    def report(self, headers, points):
        from pxr import PhysicsSchemaTools

        for header in headers:
            a = str(PhysicsSchemaTools.intToSdfPath(header.actor0))
            b = str(PhysicsSchemaTools.intToSdfPath(header.actor1))
            if WALL not in (a, b):
                continue
            link = b if a == WALL else a
            if not link.startswith(f"{EXCAVATOR}/"):
                continue
            short_name = link.rsplit("/", 1)[-1]
            start = header.contact_data_offset
            end = start + header.num_contact_data
            normal_impulse = sum(abs(float(points[i].impulse[0])) for i in range(start, end))
            self.impulse_ns[short_name] = self.impulse_ns.get(short_name, 0) + normal_impulse


@antioch.scenario(
    tags=["excavator", "collision", "evaluation"],
    capture=False,
    config=antioch.SimulationConfig(physics_dt=DT, render_dt=DT, viewport_updates=True),
)
def excavator_wall_contact(run: antioch.ScenarioRun, render: bool = False) -> None:
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.physx import get_physx_simulation_interface

    world = antioch.world()
    world.scene.add_ground_plane()
    author_wall(antioch.stage())
    contacts = WallContacts()
    subscription = get_physx_simulation_interface().subscribe_contact_report_events(contacts.report)
    world.reset()

    robot = Articulation(EXCAVATOR)
    names = list(robot.dof_names)
    boom = names.index("boom_pitch")
    initial_pose = [0.0] * len(names)
    initial_pose[boom] = radians(START_ANGLE_DEG)
    robot.set_dof_positions([initial_pose])
    robot.set_dof_velocities([[0.0] * len(names)])
    if render:
        set_camera_view(eye=[.79, -.92, .55], target=[.17, 0, .16])

    def step(tick, target):
        run.raise_if_cancelled()
        contacts.impulse_ns.clear()
        robot.set_dof_position_targets([[radians(target)]], dof_indices=[boom])
        world.step(render=render and tick % 4 == 0)
        angle = degrees(float(robot.get_dof_positions().numpy()[0, boom]))
        velocity = degrees(float(robot.get_dof_velocities().numpy()[0, boom]))
        return angle, velocity, dict(contacts.impulse_ns)

    settled = [step(i, START_ANGLE_DEG) for i in range(36)]
    starts_clear = not any(sum(impulses.values()) >= CONTACT_THRESHOLD_NS for _, _, impulses in settled)
    first_hit = None
    rows = []
    for tick in range(round(2.8 / DT)):
        t = tick * DT
        if first_hit is None:
            target = START_ANGLE_DEG + (END_ANGLE_DEG - START_ANGLE_DEG) * transition(t / APPROACH_S)
        else:
            progress = transition((t - first_hit[0]) / RETREAT_S)
            target = first_hit[1] + (START_ANGLE_DEG - first_hit[1]) * progress
        angle, velocity, impulses = step(tick, target)
        impulse = sum(impulses.values())
        impact_links = sorted(link for link, value in impulses.items() if value >= CONTACT_THRESHOLD_NS)
        if first_hit is None and impact_links:
            first_hit = (t + DT, angle, impact_links)
            print(f"Wall contact at {first_hit[0]:.3f} s: {', '.join(impact_links)}", flush=True)
        rows.append({
            "time_s": t + DT, "target_boom_deg": target, "boom_deg": angle,
            "boom_velocity_deg_s": velocity, "wall_normal_impulse_ns": impulse,
            "wall_average_normal_force_n": impulse / DT, "contact_links": "+".join(impact_links),
        })

    del subscription
    peak = max(row["wall_normal_impulse_ns"] for row in rows)
    end_clear = not any(row["contact_links"] for row in rows[-24:])
    retreated = first_hit is not None and rows[-1]["boom_deg"] < first_hit[1] - 3
    metrics = {
        "engine": "isaac_sim_6.0.1_physx", "fixture": "rc_excavator", "wall_face_m": WALL_FACE_M,
        "first_contact_s": first_hit[0] if first_hit else None,
        "first_contact_links": first_hit[2] if first_hit else [],
        "first_contact_boom_deg": first_hit[1] if first_hit else None,
        "peak_wall_normal_impulse_ns": peak, "peak_step_average_wall_force_n": peak / DT,
    }
    output = Path("outputs/excavator-wall-contact")
    output.mkdir(parents=True, exist_ok=True)
    (output / "summary.json").write_text(json.dumps(metrics, indent=2) + "\n")
    with (output / "wall-contact.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    run.add_artifact(output / "summary.json", description="Wall contact metrics and first impact")
    run.add_artifact(output / "wall-contact.csv", description="Boom angle, command, and PhysX wall impulse at 120 Hz")
    run.add_results(metrics)
    run.check("boom tracking stays finite", all(isfinite(row["boom_deg"]) for row in rows))
    run.check("starts clear of the wall", starts_clear)
    run.check("bucket hits the wall first", first_hit is not None and first_hit[2] == ["bucket"])
    run.check("wall contact produces a normal impulse", peak > CONTACT_THRESHOLD_NS)
    run.check("backs off and releases contact", retreated and end_clear)
