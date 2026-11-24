# Monza live-memory map

This is a navigation aid for the existing Windows x86-64 Monza build running under Wine. It is not a complete PhysX layout or proof that the standalone simulation matches Monza. The repository also contains uncommitted, ongoing experiments; verify their status before relying on them.

## Identify the binary first

- The matching files are `Monza/CarlaUE4/Binaries/Win64/CarlaUE4.exe` and `CarlaUE4.pdb`. The checked PDB GUID is `{56EE7C06-C0F9-4BE9-924F-0F97902EB3C7}`, age `1`. Verify the match again for a different executable.
- `monza_research/FINDINGS.md` lists PDB-derived functions using preferred image base `0x140000000`; those are virtual addresses for this build, not generic addresses or heap offsets. For a relocated image, compute `RVA = preferred_VA - preferred_image_base`, then add the actual loaded module base.
- `monza_research/pdb_physx_fields.txt`, `physx_layout_comparison.json`, and `physx_nested_comparison.json` contain PDB and Windows x64 ABI checks. `compare_physx_layouts.py` and `verify_physx_nested.py` reproduce selected checks. The matched fields and sizes are partial; headers compiled for a macOS ABI can have different offsets.
- The read-only scanner in `opus_work/verify_live/read_memory.py` currently searches for the hardcoded vtable value `0x1483704c0`. It does **not** resolve module relocation: validate the current module base and vtable before using it. Heap pointers, process IDs, actor IDs, and frame numbers in captures are ephemeral.

## Capture workflow and limits

The following describes the current local scripts, not a portable one-command harness. They are uncommitted at the time of writing and may change.

1. Run an isolated original Monza instance on localhost port `2011`; wait for the engine and RPC listener to initialize. `MONZA_SETUP.md` records the Wine and headless setup. The holder script connects to this fixed port. Avoid interfering with other sessions.
2. Run `opus_work/verify_live/hold_capture.py` with the workspace Windows Python under Wine. It saves existing world settings, enables synchronous mode with a `0.05` s fixed tick, spawns one `vehicle.tesla.model3`, ticks once, records API/snapshot fields to `opus_work/verify_live/api_capture.json`, and sleeps for up to 600 seconds without issuing further ticks.
3. While that client holds the world, run `opus_work/verify_live/read_memory.py` with the same Windows Python under Wine. It requires exactly one process named `CarlaUE4.exe`, enumerates committed readable memory, finds the configured vtable with type byte zero and a non-null actor pointer, requires exactly one candidate, and reads its wheel simulation block twice. It rejects unequal reads and writes `opus_work/verify_live/memory_capture.json`.
4. Compare `frame_returned_by_tick` with `snapshot_frame`, check the candidate count and identification, and check `read_twice_identical`. A stable double-read while the synchronous client is not ticking is stronger than an unsynchronized scan, but it does not itself prove the pointer-to-CARLA-actor association or make every engine subsystem atomic. Prevent other clients from ticking the world.
5. Let the holder exit normally so its `finally` destroys its Tesla and restores the prior world settings; terminate only the server you started. Forced termination may bypass cleanup. Both JSON files are overwritten by later runs; preserve outputs separately before repeating.

The earlier `opus_work/data/tesla_live_capture.json` is a separate, **not confirmed tick-synchronized** capture. Its rounded wheel values are useful as a cross-check, not as proof of the latest frame or final actor pose.

## Candidate navigation for this build

Offsets below are bytes, relative to the candidate or pointed-to structure, and must be revalidated against the matching PDB and Windows ABI for any new build. The capture uses little-endian 32-bit floats and 64-bit pointers.

| Location | Meaning used by the current probe | Evidence and limit |
| --- | --- | --- |
| candidate `+0` | vehicle vtable pointer | Probe compares hardcoded VA; not relocation-safe. |
| candidate `+0x0ad` | vehicle type byte | PDB `PxVehicleWheels::mType`; probe requires `0`. |
| candidate `+0x0a0` | rigid actor pointer | PDB layout and non-null check; pointer-to-CARLA actor identity is not independently established. |
| candidate `+0x010` | `mWheelsSimData` | PDB field and Windows-target header comparison. |
| candidate `+0x030` | pointer to wheels4 simulation data | `mWheelsSimData + 0x20`; probe reads 944 bytes at the pointer. |
| wheels4 `+192 + 48*i` | wheel data for index `i` | Current probe reads radius, width, mass, inertia, damping, brake, handbrake, and steering fields. |
| wheels4 `+384 + 64*i` | tire data for index `i` | Current probe reads tire stiffness, friction-versus-slip samples, and tire type; not the surface/tire friction-pair table. |
| wheels4 `+784 + 12*i` | wheel-center offset vector for index `i` | Current probe interprets the four vectors as offsets relative to COM, ordered FL, FR, RL, RR. Verify alignment and order for a different binary. |

Cross-check candidate fields against CARLA API data and use controlled, reversible interventions when possible. An earlier two-vehicle torque/RPM intervention is described in `FINDINGS.md`; it supports candidate fields but did not establish an independent mapping to CARLA actor IDs. One matching vtable is not, by itself, proof of identity.

## Frames and units

- Monza UE4/CARLA runtime and its PhysX vehicle manager use **X forward, Y right, Z up**, with CARLA's left-handed coordinates. `PhysXVehicleManager.cpp` sets up `(0,0,1)` and forward `(1,0,0)`.
- ROAR uses a right-handed frame. `ROAR_PY/roar_py_carla/roar_py_carla/utils/convert_coordinate.py` converts CARLA locations `(x,y,z)` to ROAR `(x,-y,z)` and negates pitch and yaw when converting rotations. Apply the matching inverse on return. Record whether values are world, actor-local, or COM-local.
- NVIDIA's standalone example uses **X lateral, Y up, Z forward**. The stored conversion from Unreal `(X,Y,Z)` to snippet `(Y,Z,X)` is for that example, not Monza's live runtime basis. Validate handedness and signs whenever transforming orientations or geometry; a cyclic permutation alone is not a general world-pose conversion.
- Runtime PhysX uses Unreal centimeter-scale units. Examples: 37 cm wheel radius; angular inertia/torque-like quantities in kg·cm² or kg·cm²/s² are `10,000` times their kg·m² counterparts. CARLA API fields may have their own documented units; do not apply a blanket conversion to all scalar values.
- The CARLA API reports `center_of_mass` approximately `(0.45, 0, -0.30)` m. This agrees with the extracted blueprint nudge but is not an independently read `PxRigidBody` local center-of-mass pose. Adding it to COM-relative wheel offsets to infer root-local positions assumes the final COM translation and identity rotation; those reconstructed positions remain estimates.

## Current evidence and remaining gaps

`opus_work/verify_live/memory_capture.json` records a paused synchronous capture and repeats the wheel-block read. In that capture, reported wheel radii are 37 cm, widths 12 cm, mass 20 kg, and wheel-center offsets are approximately `(128.214, ±71, -4.391)` cm front and `(-172.251, ±71, -4.391)` cm rear, relative to the COM. Consult the actual JSON for signs, precision, frame, and all other fields.

The packaged `TeslaPhysicsAsset` in `opus_work/data/tesla_blueprint.json` contains one 58-vertex chassis convex hull. `opus_work/vehicle_setup_tesla/tesla_setup.json` also records constraint anchors, but those anchors are not automatically the live wheel-center offsets. Asset extraction and the API agree on some input values; neither proves the live collision hull or final actor pose.

The live chassis convex vertices/shape transform, actor COM pose and inertia tensor, effective surface-by-tire friction-pair table, and candidate-to-actor association require independent verification. Treat friction scale `3.5`, tire friction-versus-slip graph values, and an effective material-pair friction as distinct quantities. Do not report a stable wheel block as proof of a whole-scene atomic snapshot.

For behavior checks, `monza_research/trajectories.csv` records eight controlled episodes and `baseline_trajectory.csv` records a controller lap. `opus_work/validation_compare.py` converts CARLA reference motion into the standalone replay's local forward/left frame and reports position, yaw, and speed errors. Passing its finite-output tests is not a trajectory match.
