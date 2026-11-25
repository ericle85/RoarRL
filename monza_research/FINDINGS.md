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

An early fitted approximation drifted by about 5.1 m RMSE over five-second open-loop windows on the baseline run. It did not recover the PhysX implementation and has been removed. The original trajectories remain available as reference data.

## Standalone CPU proof of concept

NVIDIA's PhysX 3.4 four-wheel vehicle example has been built and run headlessly on the Apple M3 Pro using the original x86-64 macOS build through Rosetta. The build uses the pinned source revision above, the current macOS SDK, and warnings-as-errors disabled. `build_physx_poc.sh` builds it from a supplied source checkout and runs `physx_poc.cpp` against NVIDIA's vehicle example.

Three runs of 10,000 steps at a fixed 1/60-second step took 0.269–0.286 seconds in the stepping loop: approximately 35,000–37,000 steps per second, or 583–619 times simulated real time. Each run reported a maximum speed of 17.35 m/s and the same final position. Timing excludes initialization and uses one default example vehicle on a flat plane, with the example's controls and settings. The test checks that speed and final position remain finite and that the vehicle moves.

This result demonstrates that PhysX's vehicle example can run quickly without Unreal rendering. It is not a Monza simulation: it does not use the Tesla configuration, track, competition controller, RL interface, or Monza's physics substep settings. The timing is not comparable to a complete CARLA or RL workload, and the source checkout and generated executable are not committed.

## Partial Tesla configuration experiment

`physx_tesla.cpp` applies a subset of the exported Tesla data to the standalone example: mass, engine torque curve, RPM limit, drivetrain damping, first/final gear ratios, clutch, wheel radius and brake settings, tire stiffness, and a candidate friction-pair value. `tesla_compare.py` loads `tesla_model3_physics.json`, runs this experiment, and compares its speed against the previously recorded `accelerate_full` CARLA episode. Results are in `tesla_acceleration.csv` and `tesla_acceleration_comparison.json`.

In this earlier experiment, over 180 steps of 0.05 seconds with 0.01-second standalone substeps, speed RMSE was 2.66 m/s; final speeds were 33.16 m/s standalone and 26.85 m/s in CARLA. The example was later found to have six wheels, so these historical results do not validate the four-wheel Tesla setup. The CARLA reference speed also drops sharply near the end, with no collision sensor in that earlier recording. This is a diagnostic of the incomplete setup, not a validation of numerical fidelity or a basis for fitting the physics.

## PhysX linkage and origin

- The core PhysX libraries are separate, delay-loaded DLLs in `Monza/Engine/Binaries/ThirdParty/PhysX3/Win64/VS2015`: `PhysX3PROFILE_x64.dll`, `PhysX3CommonPROFILE_x64.dll`, `PxFoundationPROFILE_x64.dll`, `PhysX3CookingPROFILE_x64.dll` and `ApexFrameworkPROFILE_x64.dll`. `CarlaUE4.exe` delay-imports 99 symbols from them, and every one appears in the corresponding DLL's export table. All 87 distinct function names among them occur in the pinned NVIDIA PhysX 3.4, PxShared and APEX 1.4 source. Only names were compared, not signatures, layouts or behavior.
- The vehicle SDK is statically linked into the executable. The PDB module list records its objects, e.g. `PhysXVehicle.dir\profile\PxVehicleUpdate.obj`, as coming from `Engine\Source\ThirdParty\PhysX3\Lib\Win64\VS2015\PhysX3VehiclePROFILE_x64.lib` in the local Unreal Engine tree. This is Epic's prebuilt third-party PhysX library, so the reference implementation is Epic's PhysX 3.4 distribution, not necessarily NVIDIA's public repository. The PDB contains no module debug streams for these objects, so their compiler flags cannot be recovered from it.
- Swapping in a different PhysX vehicle implementation therefore requires patching or detouring code in `CarlaUE4.exe`; swapping core PhysX requires Windows MSVC-ABI DLLs that export the same mangled names.

## Packaged content

- `CarlaUE4-WindowsNoEditor.pak` is pak version 11 with an unencrypted index and no compression methods; all entries are stored raw. `RoarSim/pipelines/assets/pak.py` lists its 11,397 entries and extracts by pattern using only the Python standard library.
- The packaged `CarlaUE4/Config/DefaultEngine.ini` sets `bSubstepping=True`, `bSubsteppingAsync=False`, `MaxSubstepDeltaTime=0.010000`, `MaxSubsteps=10` and `MaxPhysicsDeltaTime=0.333330`. A 0.05-second fixed tick is therefore within the substep limit of 0.1 seconds. Its physics settings also set `DefaultGravityZ=-980`, `bEnablePCM=False`, `bEnableStabilization=False` and `BounceThresholdVelocity=200`.
- `RoarSim/pipelines/assets/uasset.py` parses tagged properties from the cooked assets. Cooked tagged properties record only values that differ from class defaults; absent fields take defaults that were not independently verified.
- `BP_TeslaM3` `MovementComp` (`WheeledVehicleMovementComponent4W`): `Mass=1845`, `DragCoefficient=0.15`, `MaxRPM=15000`, torque curve `(0,400) (1890.76,500) (4800.47,499.61)`, one forward gear of ratio 2.0, `ReverseGearRatio=-2.5`, and wheel classes `BP_Tesla_FLW/FRW/RLW/RRW`. `VehicleMesh.BodyInstance.COMNudge=(45,0,-30)` cm. These agree with the CARLA API export where both expose a value.
- All four Tesla wheel blueprints set `ShapeRadius=37`, `ShapeWidth=12`, `CollisionMesh=Wheel_Shape`, `TireConfig=CommonTireConfig`, `LatStiffMaxLoad=3`, `LatStiffValue=20`, `LongStiffValue=3000`, `SuspensionMaxRaise=7.5`, `SuspensionMaxDrop=7.5` and `SuspensionNaturalFrequency=9.5`. Front wheels set `bAffectedByHandbrake=false`; rear wheels set `SteerAngle=0`. `CommonTireConfig` sets `FrictionScale=3.5`. The suspension values, shape width and reverse ratio are not exposed by the CARLA API.

## Aerodynamic drag

`UWheeledVehicleMovementComponent::UpdateDrag` is at `0x140b9d220`. Its disassembly computes `speed * |speed| * 6.25e-7 * DragCoefficient * ChassisWidth * ChassisHeight`, stores it in `DebugDragMagnitude` and applies it opposite the forward vector, only when `|forward speed| > 1.0` (Unreal units, cm/s). The constants 6.25e-7 and 1.0 were read from the executable's data, and the PDB places `DragCoefficient`, `ChassisWidth`, `ChassisHeight` and `DebugDragMagnitude` at offsets 368, 372, 376 and 392, matching the instructions' operands `0x170`, `0x174`, `0x178` and `0x188`. In SI units this is `0.625 * v * |v| * Cd * A` newtons with `A` in square metres. The Tesla blueprint does not override `ChassisWidth` or `ChassisHeight`; their default values were not verified.

## Mid-race start comparison

`RoarSim/pipelines/midrace.py` starts the standalone Tesla experiment at the CARLA speed of the `accelerate_full` episode at steps 40, 60, 80, 100 and 120, then runs 40 steps of 0.05 seconds at full throttle. Wheels start rolling without slip, the engine speed matches first gear, and drag uses an assumed 1.80 × 1.40 m area. Results are in `RoarSim/data/midrace_comparison.json`.

Speed RMSE per window was 0.34–0.89 m/s without drag and 0.35–0.89 m/s with drag, compared with 2.66 m/s over the whole run from rest. This shows most of the earlier difference came from the CARLA vehicle remaining stationary for its first 25 ticks of throttle. After that, the standalone still accelerated 0.20–0.36 m/s² less than CARLA in every window (for example 3.36 versus 3.60 m/s² from 20.7 m/s), and adding drag increased the deficit. The standalone's chassis, suspension and differential remain NVIDIA example values, so this residual is not attributed to the PhysX implementation.

## Vehicle SDK swap inside Monza

The Epic vehicle SDK inside the unmodified `CarlaUE4.exe` was replaced at runtime with NVIDIA's pinned PhysX 3.4 vehicle source, leaving the executable, Unreal, CARLA, the core PhysX DLLs, the car and the track unchanged.

- The PDB attributes 1,288 public functions in 840 `.text` contributions to the 18 objects of `PhysX3VehiclePROFILE_x64.lib`. The 18 object names are exactly the 18 `.cpp` files of the pinned `PhysX_3.4/Source/PhysXVehicle/src`.
- `RoarSim/pipelines/vehicle_swap/build_vehicle_swap.sh` compiles those 18 files with `clang-cl` for `x86_64-pc-windows-msvc` using the defines of NVIDIA's `vc14win64` profile project, and links `vehicle_swap.dll` with `lld-link` against the Windows SDK and CRT from `xwin`. `RoarSim/pipelines/vehicle_swap/vehicle_swap_table.py` matches 883 Epic function names to stock definitions. The other 405 names are mostly serialization and metadata template instances, plus small helpers that clang inlined into their callers. `PxRigidBodyExt::getVelocityAtPos` and `addForceAtPos` belong to PhysX Extensions and are forwarded to the executable's own copies.
- `RoarSim/pipelines/monza_launch.cpp` starts `CarlaUE4.exe` suspended under Wine, loads the DLL, and resumes it. On load, `RoarSim/pipelines/vehicle_swap/vehicle_swap.cpp` checks the first target's bytes against the file, then overwrites the entry of 843 Epic functions with a jump to the stock function of the same name. The remaining 40 matched functions are shorter than 5 bytes and were left unpatched. The log reported `patched 843 skipped 40 missing 0 of 883`.
- `collect.py` recorded the eight controlled episodes from each simulator on separate ports, and `RoarSim/pipelines/vehicle_swap/compare_swap.py` compares them in `RoarSim/data/vehicle_swap_comparison.json`.

Results:

- The original simulator reproduced the earlier `trajectories.csv` bit-for-bit in all eight episodes after a restart. In a second session on the same server, only the first episode (`accelerate_half`) changed, by 0.343 m, and the stock-vehicle server showed the same first-episode effect. The first episode after server start is therefore session-dependent in both; the other seven episodes were bit-identical across sessions.
- Stock source with `/fp:fast` and the static CRT was not bit-identical: maximum position differences were 0.0003–0.32 m. The large speed differences came from shared one-tick drops of 3.3–4.4 m/s in the steering episodes landing one tick apart.
- Stock source with `/fp:precise` and the static CRT was bit-identical for all four straight-line episodes and diverged in the four steering episodes only after steering began at step 60, at steps 62–70.
- **Stock source with `/fp:precise` and the dynamic CRT (`/MD`, importing `api-ms-win-crt-math` like the executable) was bit-identical to the original in all eight episodes at all 180 steps.** The remaining steering difference therefore came from the math library, not from the vehicle source.
- The competition runner with `waypoints * 3` and the camera omitted finished in 327.75 seconds on the original simulator in three runs across two sessions, and in 327.75 seconds on the bit-identical `precise_dynamic` stock-vehicle simulator in two sessions. The `fast_static` build finished in 327.80 and then 327.85 seconds in two sessions, and `precise_static` in 327.70 seconds, so lap times from the inexact builds are not stable across sessions.
- A full rerun of `RoarSim/pipelines/reproduce.sh` in fresh simulator sessions rewrote all six committed episode CSVs byte-for-byte identically.

Within these tests, Epic's prebuilt vehicle SDK behaves identically to the pinned NVIDIA PhysX 3.4 vehicle source. That is not a proof for every input, vehicle type or code path, and the core PhysX DLLs, Extensions and Wine's math library were not swapped. Bit-exact reproduction depends on IEEE-precise float semantics and the same math library results, here Wine's `ucrtbase`.

`RoarSim/pipelines/reproduce.sh <PhysX-3.4 checkout>` recreates the asset extraction (`RoarSim/data/tesla_blueprint.json`), the mid-race comparison, all three swap builds, fresh original and swapped simulator sessions, the eight episodes, the three-lap runs and the comparison. Links use `/Brepro`; with the tools recorded in `RoarSim/data/build_manifest.json`, two consecutive `precise_dynamic` builds produced the same DLL, SHA-256 `3e9e6e0c2e095b7e9c6b5a34a2d3d0fb37aece1fef90be7591e7631ed9466a53`. Its code was identical to the DLL used in the tests above, which differed only in the link timestamp.

## Core PhysX DLL swap attempt

The five core DLLs (`PxFoundation`, `PxPvdSDK`, `PhysX3Common`, `PhysX3`, `PhysX3Cooking`) were rebuilt from NVIDIA source and loaded into an otherwise unchanged Monza.

- `RoarSim/pipelines/physx_core/build_core_physx.py` reads NVIDIA's `vc14win64` profile x64 projects (sources, defines, static and DLL dependencies, the AVX custom-build step) and builds them with `clang-cl`, `/fp:precise`, `/MD`, `PX_NVTX=0`, archiving static projects with `llvm-lib`. Three source changes are needed for clang and are applied to a copy of the tree: 32 MSVC `__m128` union-member accesses in `PsWindowsInlineAoS.h` are rewritten as pointer reinterpretation, cloth's `sse2/SimdTypes.h` uses its non-MSVC struct wrapper under clang, and one `unsigned long(mask)` cast is parenthesized. Cloth's AVX file also gets `-mfma -ffp-contract=off`.
- `RoarSim/pipelines/physx_core/make_overlay.py` creates a Monza overlay: an APFS clone of `CarlaUE4.exe` (byte-identical), copies of the `Saved` directories, real files only for the replaced DLLs, and symlinks to the untouched `Monza/` for everything else. An overlay containing copies of Epic's own five DLLs reproduced all eight original episodes bit-for-bit (`RoarSim/data/overlay_control_comparison.json`) and the 327.75-second three-lap time, so the overlay itself does not change results.
- `RoarSim/pipelines/physx_core/compare_core_exports.py` compares export tables and the imports of `CarlaUE4.exe`, the APEX and NvCloth DLLs and the rebuilt DLLs (`RoarSim/data/core_export_comparison.json`). With the pinned `5e42a5f`, `PhysX3` and `PhysX3Cooking` export exactly Epic's names, but 12 imports of the executable and APEX are missing from Foundation: Epic's `MutexImpl/SyncImpl/SListImpl/ThreadImpl::getSize` return `const uint32_t&` and `ReadWriteLock::lockReader` takes no argument, whereas the pinned source returns `uint32_t` and takes `bool`. Common also exports a different heightfield utility API.
- `RoarSim/pipelines/physx_core/scan_physx_history.py` checked all 30 commits of NVIDIA's public PhysX-3.4 repository (`RoarSim/data/physx_history_scan.json`). Epic's Foundation signatures and heightfield API exist only in the first 11 commits, through `7f12de6` (patch release @22121272).
- Built at `7f12de6`, the five DLLs satisfy every import of the executable, APEX and NvCloth; the export tables differ only by an MSVC default-constructor-closure thunk and four template instances exported by clang. Monza with these DLLs crashed in `FPhysScene_PhysX::InitPhysScene + 0x652` with an access violation at `0xcdcdcdcdcdcdcdd5`. The disassembly calls `PxPhysics::createScene`, then the scene's virtual slot 117 (`0x3a8`), then slot 1 of the returned object with argument 7; `PxPvdSceneClient` slot 1 is `setScenePvdFlags` and 7 is its three flags, so Epic's `PxScene` has `getScenePvdClient` at slot 117.
- In the public history, `PxScene` has 114 virtual entries through `2c6bbe4` and 119 from `238605d`, where slot 117 is `shiftOrigin` and the five added scene-query methods are `setSceneQueryUpdateMode`, `getSceneQueryUpdateMode`, `sceneQueriesUpdate`, `checkQueries` and `fetchQueries`. No public commit has the Foundation signatures together with a `PxScene` that has `getScenePvdClient` at slot 117.

Epic's core PhysX DLLs therefore come from a PhysX 3.4 tree that is not any public NVIDIA commit: early Foundation and heightfield code combined with part of the later scene-query API. The vehicle SDK is separate and matched the public source exactly. Reproducing the core requires Epic's PhysX 3.4 source as distributed with Unreal Engine 4.26 (`Engine/Source/ThirdParty/PhysX3`), not the public repository.

## Epic UE 4.26 core PhysX swap

Epic's UE 4.26 source at commit `941e4c47bdc1aa5353d334137abcfeae1043783e` was obtained from its private Unreal Engine repository. The five core DLLs were built from `Engine/Source/ThirdParty/PhysX3` using the existing clang-cl build, with project files from the public `7f12de6` tree and three additional scene-query source files listed in Epic's CMake configuration. The source and temporary build are in the ignored `RoarSim/build/` directory; this adaptation is not yet automated by `reproduce.sh`.

- The rebuilt DLLs satisfied all core imports checked for `CarlaUE4.exe`, APEX, NvCloth and the rebuilt DLLs. Export tables differed by two additional Foundation exports, one missing PvdSDK export and four additional Common exports; PhysX3 and PhysX3Cooking had identical export names.
- An overlay replaced the five core DLLs while leaving Monza's vehicle SDK and the rest of the simulator unchanged. All eight controlled episodes matched the original recorded fields bit-for-bit across 180 steps each (`RoarSim/data/epic_source_comparison.json` and `RoarSim/data/trajectories_epic_source.csv`).
- The camera-free three-lap competition run finished in 327.75 simulated seconds, matching the original (`RoarSim/data/laps_epic_source.txt`).

These results support Epic's UE 4.26 source as a compatible core for the tested scenarios. They do not establish equivalence for every physics path or demonstrate a matching standalone or native macOS build.

## Combined vehicle and core swap

The NVIDIA vehicle replacement and Epic-source core DLLs were also run together inside Monza. All eight controlled episodes matched the original recorded position, yaw, and speed fields exactly, and the three-lap competition run finished in 327.75 simulated seconds. The comparison, trajectory, and lap time are in `RoarSim/data/combined_epic_vehicle_comparison.json`, `trajectories_combined_epic_vehicle.csv`, and `laps_combined_epic_vehicle.txt`. These results cover the tested scenarios, not every PhysX function or path.

## Live Tesla state and standalone chassis

At a held synchronous tick, a single vehicle candidate was inspected via source-derived PhysX layouts and read-only process memory. The final local PhysX center-of-mass position was approximately `(0.336104, -0.000064, 0.412067)` m in CARLA's X-forward/Y-right/Z-up frame, with identity rotation. It differs from the `(0.45, 0, -0.30)` m value exposed by CARLA PhysicsControl, which agrees with the asset's COM nudge. Reconstructing the world COM from the actor transform and this local pose agreed within 0.0026 cm. The measured mass was approximately 1845 kg and mass-space inertia diagonal approximately `(619.594, 2827.769, 3109.584)` kg·m². Source-derived offsets, candidate identity assumptions, repeated reads, and checks are in `RoarSim/pipelines/verify_live/` and `RoarSim/MEMORY_MAP.md`.

The live wheel-center offsets relative to COM, transformed by the captured pose, reproduce the four extracted constraint anchors within 0.000002 cm per component. A separate live shape capture found one chassis and four wheel convex shapes. The authored asset has 58 chassis vertices; the live cooked chassis has 50. After conversion from Unreal centimeters `(X,Y,Z)` to the standalone snippet's meters `(Y,Z,X)`, the actual cooked standalone hull and live hull differed by at most `2.85e-7` m in a bidirectional convex-solid comparison. The comparison is in `RoarSim/archive/verify_hull_friction/cooked_geometry_comparison.json`; source-derived shape layouts and cooking settings remain qualifications.

The standalone example was initially configured with six wheels, so a prior attempt to replace shape 4 replaced a wheel, not the chassis. The current build uses four wheels and verifies five actor shapes before replacing the chassis. A follow-up probe confirmed the actual chassis hull matches the live hull to within `3.28e-7` m by a bidirectional nearest-vertex bound (`RoarSim/archive/friction_behavior/four_wheel_hull_check.json`). The current prototype applies the captured COM, inertia, wheel offsets, and sprung masses, but not every original vehicle update or initial condition. Its full-throttle speed RMSE is 2.995 m/s for the recorded episode (`RoarSim/archive/friction_behavior/four_wheel_comparison.json`); this is a diagnostic, not a parameter-fitting target or a claim of equivalence.

## Track height and sampled tire friction

The unchanged user solution completed three laps of the original simulator in 327.55 simulated seconds without a recorded major collision or respawn in the headless camera-free run. The actor-origin world Z ranged from -0.003684 to 0.003127 m, a 6.8 mm range. Waypoint Z ranged from -0.7423 to 0.6000 m but is not a direct road-height measurement. These observations support a flat-plane approximation for that run, not proof that the entire collision surface is flat. The per-tick data and limits are in `RoarSim/archive/height_run/summary_3lap.json` and `height_trace_3lap.json`.

A separate original-simulator three-lap run sampled the live PhysX suspension cache. Of 10,674 read attempts, 3,328 had four hit counts of one, query type zero, and finite friction values; all four wheels in every such sample reported `2.4500000477`. Those samples span all three laps and 34 estimated 250-waypoint progress bins. The other 7,346 attempts failed the validity checks; their individual causes were not established. Progress alignment was estimated rather than frame-exact, the material was not identified, and sampled values do not prove all locations have the same coefficient. The CARLA `3.5` tire setting is a scale, not a direct measurement of the contacted surface–tire pair. See `RoarSim/archive/friction_3lap/summary.json` and `friction_trace.jsonl`.

## Component transform without oracle data

The standalone (`RoarSim/src/`) rebuilds the vehicle's Unreal component transform, used by drag's forward vector, without reading it from the oracle. With only the spawn component transform as an initial condition, `verify` matched both captured runs with zero mismatches: 65,748 substeps for run 1 and 65,710 for run 0.

- The component syncs once per frame, after the frame's ten substeps (`component_timing.py`). Bodies that are asleep are not synced.
- `USkeletalMeshComponent::GetComponentTransformFromBodyInstance` returns `RootBodyData.TransformToRoot * BodyTransform`. `TransformToRoot` is computed once at spawn as `ComponentToWorld.GetRelativeTransform(BodyWorld)`, so its float rounding depends on the spawn. For this spawn it is about a 2⁻¹⁵ cm Z offset plus a tiny rotation. A value read from a different spawn (Z 4.196e-5 cm) failed on every frame; computing it from the captured spawn state matched.
- `SyncComponentToRBPhysics` skips the update when the new transform is within 1e-4 of the current one. Otherwise it moves by `old + (new − old)`, converts the quaternion to an `FRotator` and back, and passes it through `FRotationConversionCache`. The stored location and rotator are each compared with tolerance 1e-4, and the quaternion is rebuilt from the normalized rotator. Normalizing each angle shifts it by +360 and back, which rounds yaw and roll to the float spacing near 360 (yaw steps of about 1.5e-5°).
- `FQuat::Rotator` cannot be called from the exe because its stats scope crashes, and `FRotator::Quaternion` reads `GlobalVectorConstants` that stay zero because the exe's static initializers never run. Both were ported from source and checked instruction by instruction against the disassembly and the exe's constant tables; `FMath::Atan2` is still called from the exe.

## Closed-loop competition run

`run_closed_loop.sh` drives the standalone with the unchanged competition solution and rule. Fake location, roll/pitch/yaw, velocity and collision sensors are fed by the sim, using CARLA's conversions (float32 ×0.01, ROAR's coordinate changes), and controls are applied the same frame as raw steer, throttle and brake. The sim runs as `closed_loop.exe` over a pipe because it maps `CarlaUE4.exe` at the same image base as `python.exe`.

- Run 1 matched Monza's per-tick observations and controls bit for bit for all 6,555 ticks, finishing three laps in 327.75 simulated seconds.
- In Monza's run 0, the solution's first control reached the vehicle one frame late and every later control was on time. This explains the session-dependent 327.55/327.75 lap times. With the first control delayed by one frame, the standalone matched run 0 bit for bit for all 6,551 ticks (327.55 s).
- Three laps take about 21 s of wall time under Wine.

These results cover one vehicle and controller, two spawns, no collisions or respawns, and no handbrake. The camera and occupancy-map sensors are not simulated.

## Standalone without CarlaUE4.exe

The standalone no longer loads `CarlaUE4.exe`. The PhysX vehicle SDK is compiled from NVIDIA's public PhysX 3.4 source at `5e42a5f`, and Unreal's tire force, `GetForwardVector` and `FMath::Atan2` are ported. Both replays and both closed-loop runs still match bit for bit. One source change is needed: `PxVehicleUpdate.cpp`'s wheel-angle wrap uses `10*PxPi`, which must be the float nearest 10π (`31.41592653589793f`) rather than `10` times the float `PxPi`. Without it, the run 1 replay diverges at substep 854. The five PhysX core DLLs still come from Monza.

## Open questions

- Identify local Unreal/CARLA patches. For the tested vehicle paths, the vehicle SDK matches the pinned NVIDIA source.
- Automate the Epic-source core build; determine whether a macOS build can match using the same math functions as Wine's `ucrtbase`.
- Apply and verify the matching PDB's vehicle types in Ghidra; layouts must be checked against the binary.
- Verify the surface-material identity and unsampled friction conditions.
- Capture and verify handbrake, collision, respawn and reverse behavior in the standalone.
- Run the standalone without Wine and measure its throughput for RL.
