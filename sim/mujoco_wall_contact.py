"""Run the excavator wall test in MuJoCo, with an optional desktop viewer."""

import argparse
import csv
import json
from contextlib import nullcontext
from math import degrees, radians
from pathlib import Path
from time import monotonic, sleep
from xml.etree import ElementTree as ET

import mujoco

from sim.load_replay import DT, transition

ASSET = Path(__file__).resolve().parents[1] / "digital_twin/assets/rc_excavator.urdf"
WALL_FACE_M = 0.343
START_DEG = -52.0
END_DEG = -4.0
SUBSTEPS = 8


def load_bench():
    robot = ET.parse(ASSET).getroot()
    compiler = ET.SubElement(ET.SubElement(robot, "mujoco"), "compiler")
    compiler.attrib.update(discardvisual="false", strippath="false", meshdir=str(ASSET.parent))
    spec = mujoco.MjSpec.from_string(ET.tostring(robot, encoding="unicode"))
    spec.worldbody.add_geom(
        name="wall", type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[WALL_FACE_M + .0125, 0, .162], size=[.0125, .11, .14], rgba=[.34, .49, .66, 1],
    )
    spec.worldbody.add_geom(
        name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[1, 1, .02], rgba=[.65, .68, .71, 1], contype=0, conaffinity=0,
    )
    model = spec.compile()
    model.opt.timestep = DT / SUBSTEPS
    model.dof_damping[:] = [.03, 0, .06, .03]
    return model, mujoco.MjData(model)


def run_test(model, data, viewer=None):
    from numpy import zeros

    boom = model.joint("boom_pitch").qposadr[0]
    wall = model.geom("wall").id
    mujoco.mj_resetData(model, data)
    data.qpos[boom] = radians(START_DEG)
    mujoco.mj_forward(model, data)
    impulse_wrench = zeros(6)
    first_hit = None
    rows = []
    for tick in range(round(3.1 / DT)):
        started = monotonic()
        if viewer is not None and not viewer.is_running():
            return None
        t = tick * DT
        if first_hit is None:
            target = START_DEG + (END_DEG - START_DEG) * transition((t - .30) / 1.15)
        else:
            target = first_hit[1] + (START_DEG - first_hit[1]) * transition((t - first_hit[0]) / .75)

        impulses = {}
        with viewer.lock() if viewer is not None else nullcontext():
            for _ in range(SUBSTEPS):
                for i in range(model.nv):
                    torque = -10 * data.qpos[i]
                    data.qfrc_applied[i] = min(.30, max(-.30, torque))
                torque = 4.6 * (radians(target) - data.qpos[boom]) - .23 * data.qvel[boom]
                data.qfrc_applied[boom] = min(.34, max(-.34, torque))
                mujoco.mj_step(model, data)
                for i in range(data.ncon):
                    a, b = data.contact[i].geom
                    if wall not in (a, b):
                        continue
                    other = b if a == wall else a
                    link = model.body(int(model.geom_bodyid[other])).name
                    mujoco.mj_contactForce(model, data, i, impulse_wrench)
                    impulse = abs(impulse_wrench[0]) * model.opt.timestep
                    impulses[link] = impulses.get(link, 0) + impulse
        measured = degrees(data.qpos[boom])
        hit_links = sorted(link for link, impulse in impulses.items() if impulse > .00001)
        if first_hit is None and hit_links:
            first_hit = (t + DT, measured, hit_links)
        rows.append({
            "time_s": t + DT, "target_boom_deg": target, "boom_deg": measured,
            "wall_normal_impulse_ns": sum(impulses.values()), "contact_links": "+".join(hit_links),
        })
        if viewer is not None:
            if tick % 2 == 0:
                viewer.sync()
            sleep(max(0, 1.7 * DT - (monotonic() - started)))

    passed = (
        first_hit is not None and first_hit[0] >= .30 and first_hit[2] == ["bucket"]
        and rows[-1]["boom_deg"] < first_hit[1] - 3
        and not any(row["contact_links"] for row in rows[-24:])
    )
    metrics = {
        "engine": "mujoco", "fixture": "rc_excavator", "wall_face_m": WALL_FACE_M,
        "first_contact_s": first_hit[0] if first_hit else None,
        "first_contact_links": first_hit[2] if first_hit else [],
        "first_contact_boom_deg": first_hit[1] if first_hit else None,
        "peak_wall_normal_impulse_ns": max(row["wall_normal_impulse_ns"] for row in rows),
        "passed": passed,
    }
    return metrics, rows


def save_result(output, result):
    metrics, rows = result
    output.mkdir(parents=True, exist_ok=True)
    (output / "summary.json").write_text(json.dumps(metrics, indent=2) + "\n")
    with (output / "wall-contact.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(metrics, indent=2), flush=True)
    return metrics["passed"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--view", action="store_true", help="Open a repeating desktop replay")
    parser.add_argument("--output", type=Path, default=Path("outputs/mujoco-wall-contact"))
    args = parser.parse_args()
    model, data = load_bench()
    if not save_result(args.output, run_test(model, data)):
        raise SystemExit("The wall-contact checks failed")
    if not args.view:
        return

    from mujoco import viewer

    with viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as window:
        with window.lock():
            window.cam.lookat[:] = [.16, 0, .14]
            window.cam.distance = .83
            window.cam.azimuth = 145
            window.cam.elevation = -23
            window.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
            window.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = True
        print("MuJoCo viewer opened. The wall approach and retreat repeat until you close it.", flush=True)
        while window.is_running():
            run_test(model, data, window)
            sleep(.65)


if __name__ == "__main__":
    main()
