"""Shared experiment for the local integrator and Isaac Sim."""

import argparse
import csv
import json
from bisect import bisect_right
from dataclasses import asdict, dataclass
from math import cos, degrees, isfinite, radians, sin, sqrt
from pathlib import Path

DT = 1 / 120
ARM_LENGTH = 0.30
ARM_DEPTH = 0.045
ARM_MASS = 0.30
TETHER_RADIUS = 0.24
GRAVITY = 9.81
COM_INERTIA = ARM_MASS * (ARM_LENGTH**2 + ARM_DEPTH**2) / 12
HINGE_INERTIA = COM_INERTIA + ARM_MASS * (ARM_LENGTH / 2)**2


@dataclass(frozen=True)
class Mechanics:
    inertia: float
    mass_moment_x: float
    mass_moment_z: float
    tether_x: float
    tether_z: float

    def gravity_compensation(self, angle):
        return GRAVITY * (self.mass_moment_x * cos(angle) - self.mass_moment_z * sin(angle))

    def tether_torque(self, angle, force_n):
        reach = self.tether_x * cos(angle) - self.tether_z * sin(angle)
        return -reach * force_n


SINGLE_HINGE = Mechanics(HINGE_INERTIA, ARM_MASS * ARM_LENGTH / 2, 0, TETHER_RADIUS, 0)


@dataclass(frozen=True)
class Gains:
    stiffness: float
    damping: float


NOMINAL = Gains(1.45, 0.24)
REFERENCE_FIXTURE = Gains(0.72, 0.18)


@dataclass(frozen=True)
class Input:
    time_s: float
    target_rad: float
    force_n: float


@dataclass(frozen=True)
class Sample:
    time_s: float
    target_deg: float
    force_n: float
    angle_deg: float
    commanded_target_deg: float


class LocalPlant:
    """Planar rigid link with a fixed hinge, integrated at 120 Hz."""

    def __init__(self, mechanics=SINGLE_HINGE):
        self.mechanics = mechanics

    def reset(self):
        self.angle = 0.0
        self.velocity = 0.0

    def state(self):
        return self.angle, self.velocity

    def step(self, applied_nm, *, angle, force_n):
        gravity_nm = -self.mechanics.gravity_compensation(self.angle)
        self.velocity += DT * (applied_nm + gravity_nm) / self.mechanics.inertia
        self.angle += DT * self.velocity


def transition(progress):
    progress = max(0.0, min(1.0, progress))
    return progress**2 * (3 - 2 * progress)


def inputs(peak_n, start_s, end_s):
    ramp = 0.15
    for step in range(4 * 120):
        t = step * DT
        lift = transition((t - 0.25) / 1.35) - transition((t - 2.9) / 0.75)
        pull = transition((t - start_s) / ramp) - transition((t - end_s) / ramp)
        yield Input(t, radians(26) * lift, peak_n * pull)


def rollout(plant, gains, commands, compensation=None, mechanics=SINGLE_HINGE):
    plant.reset()
    samples = []
    for command in commands:
        theta, velocity = plant.state()
        gravity_compensation = mechanics.gravity_compensation(theta)
        load_nm = mechanics.tether_torque(theta, command.force_n)
        target = command.target_rad
        if compensation is not None:
            target -= load_nm / compensation.stiffness
        drive_nm = gains.stiffness * (target - theta) - gains.damping * velocity
        samples.append(Sample(command.time_s, degrees(command.target_rad), command.force_n,
                              degrees(theta), degrees(target)))
        plant.step(drive_nm + gravity_compensation + load_nm, angle=theta, force_n=command.force_n)
    return samples


def fit_gains(training, mechanics=SINGLE_HINGE):
    """Choose effective stiffness and damping by replaying the recorded pulls."""
    plant = LocalPlant(mechanics)

    def loss(gains):
        return sum(
            sum((prediction.angle_deg - observation.angle_deg) ** 2
                for prediction, observation in zip(rollout(plant, gains, commands, mechanics=mechanics), observed, strict=True))
            for commands, observed in training
        )

    center = NOMINAL
    for stiffness_step, damping_step in [(0.20, 0.045), (0.05, 0.012), (0.012, 0.003)]:
        candidates = (
            Gains(max(0.20, center.stiffness + i * stiffness_step), max(0.025, center.damping + j * damping_step))
            for i in range(-4, 5) for j in range(-4, 5)
        )
        center = min(candidates, key=loss)
    return center


def rmse(actual, expected):
    squared_errors = [(a - b) ** 2 for a, b in zip(actual, expected, strict=True)]
    return sqrt(sum(squared_errors) / len(squared_errors))


def command_trace(samples):
    return [Input(sample.time_s, radians(sample.target_deg), sample.force_n) for sample in samples]


def read_recording(path):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    samples = [Sample(float(row["time_s"]), float(row["target_deg"]), float(row["force_n"]),
                      float(row["angle_deg"]), float(row["target_deg"])) for row in rows]
    if len(samples) < 2:
        raise ValueError(f"{path} needs at least two samples")
    for index, sample in enumerate(samples):
        if not all(isfinite(value) for value in asdict(sample).values()):
            raise ValueError(f"{path} contains a non-finite value at sample {index}")
        if index and sample.time_s <= samples[index - 1].time_s:
            raise ValueError(f"{path} timestamps must increase strictly")
        if sample.force_n < 0:
            raise ValueError(f"{path} must express downward tension as positive newtons")
    times = [sample.time_s - samples[0].time_s for sample in samples]
    if times[-1] < DT:
        raise ValueError(f"{path} is shorter than one simulation step")
    resampled = []
    for index in range(int(times[-1] / DT + 1e-9) + 1):
        time = index * DT
        right = min(bisect_right(times, time), len(times) - 1)
        fraction = min(1.0, (time - times[right - 1]) / (times[right] - times[right - 1]))
        a, b = samples[right - 1], samples[right]
        target = a.target_deg + fraction * (b.target_deg - a.target_deg)
        force = a.force_n + fraction * (b.force_n - a.force_n)
        angle = a.angle_deg + fraction * (b.angle_deg - a.angle_deg)
        resampled.append(Sample(time, target, force, angle, target))
    return resampled


def experiment(plant, engine, recordings=None, mechanics=SINGLE_HINGE):
    def replay(gains, commands, compensation=None):
        return rollout(plant, gains, commands, compensation, mechanics)

    if recordings is None:
        training = []
        for config in [(0.34, 0.65, 1.18), (0.57, 1.52, 2.49)]:
            commands = list(inputs(*config))
            training.append((commands, replay(REFERENCE_FIXTURE, commands)))
    else:
        training = [(command_trace(samples), samples) for samples in recordings[:2]]
    learned = fit_gains(training, mechanics)

    # This run was withheld from the fit, including its pull magnitude and timing.
    if recordings is None:
        commands = list(inputs(0.68, 0.91, 2.05))
        observed = replay(REFERENCE_FIXTURE, commands)
    else:
        observed = recordings[2]
        commands = command_trace(observed)
    stock = replay(NOMINAL, commands)
    fitted = replay(learned, commands)

    traces = {"training_1": training[0][1], "training_2": training[1][1], "held_out_reference": observed,
              "held_out_nominal": stock, "held_out_calibrated": fitted}
    metrics = {
        "engine": engine,
        "reference_source": "simulated_fixture" if recordings is None else "physical_csv",
        "nominal": asdict(NOMINAL),
        "calibrated": asdict(learned),
        "held_out_nominal_rmse_deg": rmse([s.angle_deg for s in stock], [s.angle_deg for s in observed]),
        "held_out_calibrated_rmse_deg": rmse([s.angle_deg for s in fitted], [s.angle_deg for s in observed]),
    }
    if recordings is None:
        nominal_compensated = replay(REFERENCE_FIXTURE, commands, compensation=NOMINAL)
        compensated = replay(REFERENCE_FIXTURE, commands, compensation=learned)
        traces["held_out_nominal_compensated"] = nominal_compensated
        traces["held_out_compensated"] = compensated
        metrics["reference_tracking_rmse_deg"] = rmse([s.angle_deg for s in observed], [s.target_deg for s in observed])
        metrics["nominal_compensated_tracking_rmse_deg"] = rmse(
            [s.angle_deg for s in nominal_compensated], [s.target_deg for s in nominal_compensated]
        )
        metrics["compensated_tracking_rmse_deg"] = rmse([s.angle_deg for s in compensated], [s.target_deg for s in compensated])
    return metrics, traces


def write_results(directory, metrics, traces):
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "summary.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")
    with (directory / "trajectories.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, ["trace", *Sample.__annotations__])
        writer.writeheader()
        for name, samples in traces.items():
            writer.writerows({"trace": name, **asdict(sample)} for sample in samples)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("outputs/local"))
    parser.add_argument("--physical", nargs=3, type=Path, metavar=("TRAIN1", "TRAIN2", "HOLDOUT"))
    args = parser.parse_args()
    try:
        recordings = [read_recording(path) for path in args.physical] if args.physical else None
    except (KeyError, OSError, ValueError) as exc:
        parser.error(str(exc))
    result = experiment(LocalPlant(), "local_120_hz_integrator", recordings)
    write_results(args.output, *result)
    print(json.dumps(result[0], indent=2))


if __name__ == "__main__":
    main()
