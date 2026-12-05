# RC excavator twin

This rig is a photo-based reconstruction of the team's yellow RC excavator. The target use is a bench-mounted robot responding to a measured tether pull. The generated files share the same joint geometry, visual proportions and approximate inertial properties.

- `assets/rc_excavator.usda` is a self-contained OpenUSD asset. Reference its default prim in an Isaac Sim scene at the world origin. The floor anchor holds the tracks in place. The scene supplies gravity, lighting, and a ground plane. Four provisional position drives hold the neutral pose. For effort control, set the corresponding drive stiffness and damping to zero before applying joint torque.
- `assets/rc_excavator.urdf` is the portable rig. Keep `assets/meshes/` next to it. For the same bench setup in Isaac Sim's URDF importer, choose **Fixed** base and import the authored inertia and colliders. Preserve fixed joints if the marker frames are needed. [Isaac Sim URDF importer](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/importer_exporter/ext_isaacsim_asset_importer_urdf.html)

| Joint | Motion | Estimated range |
| --- | --- | --- |
| `slew` | Turns the upper body about Z | −170° to 170° |
| `boom_pitch` | Rotates the main boom about Y. Negative raises the boom. | −60° to 21° |
| `stick_pitch` | Rotates the stick about Y | −67° to 57° |
| `bucket_curl` | Rotates the bucket about Y | −70° to 75° |

The `tether_mount` frame is attached to the boom at `(0.184, 0, 0.071)` m relative to its pivot. `boom_imu` marks the flat side of the boom. `bucket_tip` provides a tracking point. Isaac Sim can apply the measured tether force at the mount, or project its moment onto the boom axis for the single-joint load-replay experiment.

For a cloud scenario, sync the asset to the simulator alongside the scenario files. Replace the primitive fixture with a reference at the origin, then bind the `boom_pitch` joint by name. The referenced marker path is `/World/Excavator/boom/tether_mount`.

```python
prim = stage.DefinePrim("/World/Excavator", "Xform")
prim.GetReferences().AddReference(str(asset_path.resolve()))
```

## Calibration

The model assumes a 278 mm track footprint and a total mass of 0.805 kg. Link masses, inertias, drive gains and joint limits are provisional. The tracks are fixed, and the visible cylinders travel with their links as rigid details. Before comparing predictions with hardware, measure track length, pivot-to-pivot distances, bench pose, tether offset and total mass. Observe which joints the stock remote can drive independently. Record an unloaded and a loaded movement to fit the effective response, then verify it on a separate pull.

`build_excavator.py` is the source for the two exports. Install `usd-core` in a Python environment and run `python digital_twin/build_excavator.py` from the repository root to regenerate them.
