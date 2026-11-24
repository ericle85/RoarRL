# Approaches tried

The goal is a fast, headless environment that reproduces the Monza simulator's vehicle behavior. This file records methods and their limits; detailed measurements and addresses are in `FINDINGS.md`.

## Run the original simulator on the Mac

Monza's Windows executable was launched through Wine. Running the executable directly avoided its prerequisite installer. Unreal's `-nullrhi` option allowed the simulator to run without a graphics backend, and its CARLA server was accessible on localhost. A Windows Python 3.8 installation under Wine ran the CARLA 0.9.12 client and ROAR_PY.

The competition runner's RGB camera crashed the headless simulator. A temporary in-memory change omitted the camera without editing the submission. The user's controller then completed a lap. The original competition controller was also run for a lap and recorded. `MONZA_SETUP.md` describes the setup.

Graphical attempts used Wine DirectX 12 and Whisky/DXVK DirectX 11. They either asserted, stalled, or stopped responding; a stable 3D view was not established.

## Query the supported CARLA API

`extract.py` retrieved Monza's OpenDRIVE geometry and a spawned Tesla Model 3's exposed physics settings. Results are in `monza.xodr` and `tesla_model3_physics.json`. The API is useful for control and some parameters, but does not expose all vehicle, collision, or material state required to recreate the simulator.

## Fit a model from recorded trajectories

`collect.py` recorded controlled throttle, brake, and steering runs. `fit.py` fitted an approximate acceleration and yaw-rate model; `baseline.py` recorded the original competition controller, and `compare.py` replayed its controls through the fitted model. The fitted model drifted substantially and does not recover the physics implementation. These records are reference data, not the preferred reconstruction method.

## Inspect and decompile the packaged executable

The bundled PDB was checked against the executable's GUID and age. LLVM's PDB tools exposed function names, addresses, and type records. Ghidra decompiled selected CARLA, Unreal, and PhysX vehicle functions; the resulting pseudocode is in `decompiled_vehicle.txt`.

A full Ghidra PDB type import deserialized the PDB but did not finish applying its types during the attempt. It produced alignment warnings, and no fully typed decompilation resulted. `ApplyMonzaPdb.java` preserves the attempted import; `pdb_physx_fields.txt` contains independently extracted PDB field records.

## Compare NVIDIA's PhysX source with Monza

The decompiled four-wheel update and PDB-resolved calls were compared with NVIDIA PhysX 3.4 source at revision `5e42a5f112351a223c19c17bb331e6c55037b8eb`. Sixteen identifiable call names matched. Windows x86-64 ABI probes also matched selected class sizes, field offsets, and enum values against the PDB; using the native macOS ABI changed at least one offset. The scripts and machine-readable results are `match_physx.py`, `physx_source_match.json`, `compare_physx_layouts.py`, `physx_layout_comparison.json`, `verify_physx_nested.py`, and `physx_nested_comparison.json`.

The drivetrain inspection additionally compared the compiled `processGears` branches with the pinned source's gear state machine. It found corresponding transitions and timer handling, but this manual inspection is not a proof of the complete function or of other vehicle physics.

`verify_susp_tire_calls.py` compares six PDB-resolved direct suspension/tire call targets with constructs in the pinned source. Its results are in `physx_susp_tire_call_match.json`. This is another structural check; it does not establish equivalence of the inlined tire math.

These checks provide evidence of common implementation lineage, not proof that all code, inlined operations, compile settings, or numerical behavior are identical.

## Build standalone CPU PhysX

NVIDIA's four-wheel vehicle example was built for macOS x86-64 and run under Rosetta without Unreal or rendering. `build_physx_poc.sh` builds it from a supplied pinned PhysX checkout; `physx_poc.cpp` benchmarks vehicle steps. It achieved approximately 35,000–37,000 steps per second in the stepping loop in three tests, excluding startup.

That benchmark used NVIDIA's default vehicle on a flat plane, not the Tesla or Monza. It is not a benchmark of the final RL environment. The temporary NVIDIA source checkout and built executables are not included in the repository.

## Configure a partial Tesla

`physx_tesla.cpp` applies a subset of the API-exported Tesla values to the standalone example. `tesla_compare.py` compares its acceleration with a recorded CARLA run. Its current chassis, suspension, differential, friction mapping, controls, and initial conditions are incomplete or unmatched, so the speed difference does not establish an implementation difference. This comparison is a diagnostic, not a fitted replacement or a proof.

## Inspect live simulator memory

Windows `ReadProcessMemory` under Wine read Monza while it was running. PDB vtable and layout information was used to find candidate `PxVehicleDrive4W` objects. A two-vehicle intervention changed one car's torque and RPM settings through CARLA; the corresponding values appeared among the memory candidates with the expected PhysX unit conversions. This supports those offsets and fields, but actor-to-object identity, atomic snapshots, and other fields require further work.

The ROAR_PY control translation was also checked: when the runner enables automatic gearing, `target_gear` from the submission is not copied into the CARLA control. The live automatic gearbox state is separate from that ignored submission input.

## Try a narrowly scoped formal proof

An exploratory Z3 model compared the decoded Monza `getAnalogInput` instructions with the NVIDIA source's array access. It returned `unsat` for a disagreement for all valid indices, assuming the manually modeled instruction semantics, PDB field offset, valid memory, and ABI. The exploratory model is in `/private/tmp` and is not a whole-function binary-to-source verification pipeline. It does not prove the vehicle dynamics or entire simulator equivalent.

## Remaining work

The preferred direction is to compare the implementation, recover exact initialization and runtime state, and reproduce the surrounding control, timestep, collision, and material behavior. Formal checks should state their exact scope and assumptions. Reference trajectories can help check an implementation after reconstruction, but passing samples does not prove equivalence for all inputs.
