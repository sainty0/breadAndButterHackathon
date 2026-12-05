# Bread and Butter Hackathon

A clip-on tether applies a measured pull to a moving robot joint. Two force traces calibrate the twin's effective stiffness and damping. A third pull measures whether the model learned to predict a new disturbance. The simulation also uses the learned stiffness to adjust the joint target during the pull and scores the tracking improvement. See the [photo-based excavator rig](digital_twin/README.md) for the OpenUSD and URDF assets.

## Run the physics experiment locally

```bash
uv sync --locked
uv run python -m sim.load_replay
uv run python -m sim.export_mcap outputs/local
```

The local runner integrates a one-link rigid body at 120 Hz. It creates `outputs/local/summary.json`, `trajectories.csv`, and `load-replay.mcap`. The default reference fixture uses simulated measurements and an actuator stiffness unknown to the fitter. The single-link model uses an assumed 30 cm boom and a tether point 24 cm from the hinge. The dimensions and physical parameters live in `sim/load_replay.py`.

## Run Isaac Sim on Antioch

Accept the hackathon invitation and sign in with the invited account. The project uses the public starter's Isaac Sim 6.0.1 image and SDK pin. The excavator scenario syncs the OpenUSD asset from this repository. [Antioch starter](https://github.com/antioch-robotics/alloy-hackathon/blob/main/docs/onboarding.md)

```bash
uv sync --locked --extra antioch
uv run --no-sync python -m sim.setup_antioch
uv run --no-sync antioch auth login
uv run --no-sync antioch auth switch --org org_HnzN6KJUhcYpReO2
uv run --no-sync antioch scenario collect excavator_load_replay
uv run --no-sync antioch scenario run excavator_load_replay --no-stream
```

If your checkout already has an `antioch.yaml`, copy the `digital_twin/assets` sync entry from `antioch.example.yaml` into `services.sim.sync`. The `load_replay` scenario uses the original single-hinge fixture.

Use `--stream --set render=true` for a live viewport. In `excavator_load_replay`, the slew, stick and bucket drives hold their neutral targets while the boom responds to the pull. The red line represents the downward tether force at the mount. The scenario applies the equivalent moment at the boom hinge and publishes checks, `summary.json`, and `trajectories.csv`.

## Drive the bucket into a wall

On a Mac, open the local MuJoCo viewer from the repository root:

```bash
uv run --no-project --python 3.12 --with mujoco==3.17.0 mjpython -m sim.mujoco_wall_contact --view
```

The window repeats the approach, impact and retreat. Drag to orbit and scroll to zoom. For a headless local run, use `python` in place of `mjpython` and omit `--view`. The local run saves its trace and results under `outputs/mujoco-wall-contact/`.

To run the same wall test in Isaac Sim on Antioch:

```bash
uv run --no-sync antioch scenario run excavator_wall_contact --no-stream
```

One position drive lowers the boom toward a fixed PhysX wall. The other three joints hold neutral. The test starts clear, verifies that the bucket makes first contact, and commands the boom back once PhysX reports an impulse. It saves the commanded and measured boom angle, contact time, contacting link and normal impulse. The wall-force column estimates average force over each 120 Hz physics step.

For the physical comparison, use a stationary excavator and a padded stop. If the added servo drives the boom, use the same start and approach in the physical run. If the added servo pulls on the arm as a disturbance, use the excavator's drive for the approach and trigger the pull at the contact pose. Record command, measured boom angle, and contact or pull time on one clock. A load cell lets the team compare force traces too. The wall distance, servo parameters and collision geometry start from estimates.

## Fit the twin to physical recordings

Use two training CSVs and one separate held-out CSV. Each needs `time_s,target_deg,force_n,angle_deg`. Use a common zero for target and measured angle, start from the horizontal pose at rest, and record downward tether tension as positive newtons. Align all four signals to the same timeline. The local runner resamples to the 120 Hz integration grid. Preserve the real timestamps and sample fast enough to capture the pull itself.

```bash
uv run --no-sync python -m sim.load_replay --physical train-a.csv train-b.csv holdout.csv --output outputs/physical
uv run --no-sync python -m sim.export_mcap outputs/physical
```

The local physical CSV path evaluates prediction accuracy with the single-link model. Testing active compensation on the excavator would require a programmable interface for the boom.

## Inspect the evidence in Alloy

For an Antioch run, download `summary.json` and `trajectories.csv` into one directory and pass it to `sim.export_mcap` as above. Upload `load-replay.mcap` as an Alloy Mission. Compare the `/load_replay/held_out_reference`, `/load_replay/held_out_nominal`, and `/load_replay/held_out_calibrated` channels over the same force trace. Synthetic runs are labeled `simulated_fixture` in their summary and MCAP metadata. [Alloy Mission upload](https://docs.usealloy.ai/docs/agent-platform/getting-started)
