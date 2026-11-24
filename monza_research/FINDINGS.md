# Monza vehicle physics findings

## Binary and symbols

- Monza is a Windows x86-64 CARLA build. Its logs identify Unreal Engine 4.26.2 and the PhysX physics backend. Its CARLA server reports `0.9.12-dirty`.
- `Monza/CarlaUE4/Binaries/Win64/CarlaUE4.pdb` is an unstripped 1.1 GB PDB. Its GUID `{56EE7C06-C0F9-4BE9-924F-0F97902EB3C7}` and age `1` match `CarlaUE4.exe`.
- The PDB records identify `PhysX3VehiclePROFILE_x64.lib` as a linked input. They identify the following function addresses in this executable, using its preferred image base `0x140000000`:

| Function | Address |
| --- | --- |
| `ACarlaWheeledVehicle::SetSteeringInput` | `0x140b46b60` |
| `UWheeledVehicleMovementComponent::TickVehicle` | `0x140b9c280` |
| `UWheeledVehicleMovementComponent4W::UpdateSimulation` | `0x140b9d480` |
| `physx::PxVehicleUpdates` | `0x146656c30` |
| `physx::PxVehicleUpdate::update` | `0x14665ef50` |
| `physx::PxVehicleUpdate::updateDrive4W` | `0x146660010` |
| `physx::processSuspTireWheels` | `0x146659120` |

The addresses are virtual addresses in this build, not universal offsets. Ghidra decompilation of these functions is in `decompiled_vehicle.txt`. It was generated without importing the full PDB types, and the pseudocode is not compilable original source.

LLVM's PDB type records report that `physx::PxVehicleWheels::mType` is at offset `0xad`, `mWheelsSimData` at `0x10`, and `mWheelsDynData` at `0x70`. The first offset agrees with the vehicle-type discriminator observed in the decompiled `PxVehicleUpdate::update`. The extracted PDB records are in `pdb_physx_fields.txt`. These are offsets from the object address in this build; other layouts still need independent validation.

`ApplyMonzaPdb.java` is an attempted Ghidra PDB import and typed decompilation script. Ghidra deserialized the PDB but did not finish applying its types after more than four minutes, and emitted many type-alignment warnings; the attempt was stopped. No fully typed decompilation was produced. Treat the independent LLVM PDB records as the confirmed partial result.

## NVIDIA source comparison

NVIDIA's published [PhysX 3.4 vehicle source](https://github.com/NVIDIAGameWorks/PhysX-3.4/blob/5e42a5f112351a223c19c17bb331e6c55037b8eb/PhysX_3.4/Source/PhysXVehicle/src/PxVehicleUpdate.cpp) at commit `5e42a5f112351a223c19c17bb331e6c55037b8eb` is a strong structural match. The source file's SHA-256 is `34c08e786fa4bfb133fe625d0113ed19d6c5d6b88f2281c43685ef1747bc912d`.

Inside Monza's `updateDrive4W`, PDB-resolved direct call targets match 16 function names called by the NVIDIA source, including `processGears`, `processSuspTireWheels`, `solveDrive4WInternaDynamicsEnginePlusDrivenWheels`, `integrateWheelRotationAngles`, `procesAntiRollSuspension`, and `integrateBody`. The detailed address-to-source-line mapping is in `physx_source_match.json`. `match_physx.py` reproduces that comparison using the pinned source file, the Monza PDB, and Homebrew LLVM's `llvm-pdbutil`.

A separate ABI-aware comparison checked 37 direct member offsets across five vehicle classes. All 37 matched Monza's PDB when the NVIDIA headers were compiled for the Windows x86-64 MSVC ABI. One padding field differs in name: Monza calls it `mPad`, while NVIDIA calls it `mPad0`; both are 14 bytes at offset `0xae`. This naming difference alone does not establish a physics difference.

The ABI matters: `PxVehicleDrive4W::mDriveSimData` is at offset 288 in Monza's PDB and the Windows-target probe, but at 284 in the macOS-native probe. The detailed results are in `physx_layout_comparison.json`; `compare_physx_layouts.py` and `physx_layout_probe.cpp` reproduce the comparison using the pinned NVIDIA source and Clang. The source checkout used for this comparison was temporary and is not included in the project.

An extended Windows ABI probe matched **20 selected class/struct sizes, 121 direct-member offsets, and 48 enum values** against the PDB and pinned headers. Results are in `physx_nested_comparison.json`; `verify_physx_nested.py` and `physx_nested_probe.cpp` reproduce the checks. These cover selected types and fields, not every transitive layout, exact member type, compiler setting, or runtime behavior.

This is evidence of a shared implementation lineage, **not proof of identical machine code, numerical behavior, compiler settings, constants, data layouts, or absence of local patches**. Inline functions are not covered by the call-name comparison. The source revision was selected as a reference, not established as Monza's exact build revision.

## Extracted simulator data

- `monza.xodr`: OpenDRIVE exported from the running CARLA server. It contains two road elements totaling approximately 5.62 km. It is not known to reproduce all collision meshes, elevation details, or surface materials.
- `tesla_model3_physics.json`: parameters exposed by CARLA for the Tesla Model 3. The values are useful but do not cover every runtime PhysX or Unreal setting.
- `extract.py`: exports the above through the CARLA API and removes its temporary vehicle.

## Live memory cross-check

A read-only Wine `ReadProcessMemory` experiment located two live `PxVehicleDrive4W` candidates using the PDB-identified vtable, vehicle type byte and non-null actor pointer. Two temporary Tesla vehicles were spawned; the second was changed through CARLA from 15,000 to 9,000 maximum RPM and its torque curve was halved. CARLA reported peak torque values of 500 and 250, and the two memory candidates reported peak torque values of 5,000,000 and 2,500,000 in PhysX's centimeter-based units. The candidates' maximum angular speeds were 1570.7965 and 942.4779 radians/second, agreeing with the corresponding RPM values after conversion. Both reported first/final gear ratios 2.0/4.0 and 0.5-second shift time, agreeing with CARLA's exposed settings. This intervention supports the identified fields and unit mapping, but does not independently map the actor pointers to CARLA actor IDs.

Both candidates also reported a differential front/rear split of approximately 0.45, left/right splits of 0.5, biases of 1.3, differential type 0, and automatic gearing with current and target gear values of 1. These internal fields are not independently confirmed by CARLA's public API. The readings were not synchronized atomically to a tick, and runtime process IDs, addresses, and the number of candidates can change. The exploratory scripts used a fixed Wine process ID and are in `/private/tmp`; they are not a reliable general-purpose extractor. Both test vehicles were destroyed after the experiment.

The competition runner passes `auto_gear=True` when spawning the Tesla. In the checked ROAR_PY implementation, automatic mode does not copy a submission's `target_gear` into `carla.VehicleControl`; manual gear shifting is only enabled when `auto_gear` is false. A local translation check with target gears 1 and 5 produced identical CARLA controls. The exported Tesla configuration has one forward gear. These findings explain why changing `target_gear` in the submission would not affect the automatic-mode test, but do not establish the cause of the observed acceleration startup delay.

## Validation data, not a reconstructed engine

`trajectories.csv` contains controlled runs. `baseline_trajectory.csv` records one original competition-controller lap in headless CARLA: 11,086 fixed steps of 0.05 seconds, with no collision impulse over the test's threshold. Its controller source was obtained from the competition repository's `upstream/main` at commit `ab19e1b`, and the camera was omitted because the headless rendering backend could not provide it.

`fit.json` and `baseline_comparison.json` describe an early fitted approximation. It drifted by about 5.1 m RMSE over five-second open-loop windows on the baseline run. This approximation is not the recovered PhysX implementation and should be used only as a preliminary comparison.

## Standalone CPU proof of concept

NVIDIA's PhysX 3.4 four-wheel vehicle example has been built and run headlessly on the Apple M3 Pro using the original x86-64 macOS build through Rosetta. The build uses the pinned source revision above, the current macOS SDK, and warnings-as-errors disabled. `build_physx_poc.sh` builds it from a supplied source checkout and runs `physx_poc.cpp` against NVIDIA's vehicle example.

Three runs of 10,000 steps at a fixed 1/60-second step took 0.269–0.286 seconds in the stepping loop: approximately 35,000–37,000 steps per second, or 583–619 times simulated real time. Each run reported a maximum speed of 17.35 m/s and the same final position. Timing excludes initialization and uses one default example vehicle on a flat plane, with the example's controls and settings. The test checks that speed and final position remain finite and that the vehicle moves.

This result demonstrates that PhysX's vehicle example can run quickly without Unreal rendering. It is not a Monza simulation: it does not use the Tesla configuration, track, competition controller, RL interface, or Monza's physics substep settings. The timing is not comparable to a complete CARLA or RL workload, and the source checkout and generated executable are not committed.

## Partial Tesla configuration experiment

`physx_tesla.cpp` applies a subset of the exported Tesla data to the standalone example: mass, engine torque curve, RPM limit, drivetrain damping, first/final gear ratios, clutch, wheel radius and brake settings, tire stiffness, and a candidate friction-pair value. `tesla_compare.py` loads `tesla_model3_physics.json`, runs this experiment, and compares its speed against the previously recorded `accelerate_full` CARLA episode. Results are in `tesla_acceleration.csv` and `tesla_acceleration_comparison.json`.

Over 180 steps of 0.05 seconds, with 0.01-second standalone substeps, speed RMSE was 2.66 m/s. The final speeds were 33.16 m/s standalone and 26.85 m/s in CARLA. These inputs and initial conditions are not fully matched: the standalone uses a flat plane and the NVIDIA example's chassis geometry, suspension defaults, differential and starting behavior; center of mass, drag, friction mapping, and controls are not fully matched or verified. The CARLA reference speed also drops sharply near the end, with no collision sensor in that earlier recording. This is a diagnostic of the incomplete setup, not a validation of numerical fidelity or a basis for fitting the physics.

## Open questions

- Identify Monza's exact PhysX source revision and local Unreal/CARLA patches.
- Apply and verify the matching PDB's vehicle types in Ghidra; layouts must be checked against the binary.
- Extract missing runtime vehicle state, collision geometry, surface friction, and simulation-step settings.
- Determine whether a standalone build using the matching PhysX implementation can reproduce the simulator and achieve useful throughput on Apple Silicon.
