"""Package a load replay's traces as a numeric MCAP recording for Alloy."""

import argparse
import csv
import json
from pathlib import Path
from time import time_ns

from mcap.writer import Writer

from sim.load_replay import Sample


def export(run_directory, output):
    metrics = json.loads((run_directory / "summary.json").read_text())
    schema = {
        "type": "object",
        "properties": {field: {"type": "number"} for field in Sample.__annotations__},
        "required": list(Sample.__annotations__),
    }
    with (run_directory / "trajectories.csv").open(newline="") as file:
        samples = sorted(csv.DictReader(file), key=lambda row: float(row["time_s"]))
    if not samples:
        raise ValueError("No trajectory samples to export")
    output.parent.mkdir(parents=True, exist_ok=True)
    epoch = time_ns() - round(float(samples[-1]["time_s"]) * 1e9)
    with output.open("wb") as file:
        writer = Writer(file)
        writer.start(library="bread-and-butter-load-replay")
        writer.add_metadata("load_replay", {"reference_source": metrics["reference_source"], "engine": metrics["engine"]})
        schema_id = writer.register_schema("LoadReplaySample", "jsonschema", json.dumps(schema).encode())
        channels = {
            trace: writer.register_channel(f"/load_replay/{trace}", "json", schema_id)
            for trace in sorted({row["trace"] for row in samples})
        }
        for row in samples:
            measurement = {field: float(row[field]) for field in Sample.__annotations__}
            timestamp = epoch + round(measurement["time_s"] * 1e9)
            writer.add_message(channels[row["trace"]], timestamp, json.dumps(measurement, allow_nan=False).encode(), timestamp)
        writer.finish()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="Directory containing summary.json and trajectories.csv")
    parser.add_argument("--output", type=Path, help="Defaults to load-replay.mcap inside the run directory")
    args = parser.parse_args()
    output = args.output or args.directory / "load-replay.mcap"
    export(args.directory, output)
    print(output)


if __name__ == "__main__":
    main()
