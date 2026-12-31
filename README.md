<div align="center">

<h1>FARRedux</h1>

<p>Drop-in KSPBurst LLVM-12 AVX2 and zero-GC performance fork of Ferram Aerospace Research Continued v0.17.0.0 "Maxwell" for Kerbal Space Program 1.12.5, with flat value-type voxels, batch body and wing kernels, BVH hydrodynamics, and HUD and Editor aero APIs.</p>

<p>
  <img src="https://img.shields.io/badge/KSP-1.12.5-0f172a?style=flat-square" alt="KSP 1.12.5">
  <img src="https://img.shields.io/badge/version-0.17.0.0-0284c7?style=flat-square" alt="Version 0.17.0.0">
  <img src="https://img.shields.io/badge/.NET-4.8-1e293b?style=flat-square" alt=".NET 4.8">
  <img src="https://img.shields.io/badge/KSPBurst-LLVM--12%20AVX2-0284c7?style=flat-square" alt="KSPBurst LLVM-12 AVX2">
  <img src="https://img.shields.io/badge/tests-487%2F487%20pass-15803d?style=flat-square" alt="487 unit tests passing">
  <img src="https://img.shields.io/badge/license-GPLv3-334155?style=flat-square" alt="License GPLv3">
</p>

<p>
  <a href="#overview">Overview</a> |
  <a href="#four-phase-performance-overhaul">Performance overhaul</a> |
  <a href="#recorded-benchmarks">Benchmarks</a> |
  <a href="#extended-farapi-endpoints">Extended FARAPI</a> |
  <a href="#drop-in-compatibility">Compatibility</a> |
  <a href="#installation">Installation</a> |
  <a href="#building-from-source">Build</a> |
  <a href="#upstream-credits-and-license">Credits and license</a>
</p>

</div>

## Overview

FARRedux forks [KSPModStewards/Ferram-Aerospace-Research](https://github.com/KSPModStewards/Ferram-Aerospace-Research) `v0.17.0.0` "Maxwell" at upstream commit `c27d4be7` and re-engineers its voxelization, aerodynamic body and wing evaluation, and hydrodynamics hot paths for low GC pressure and native `KSPBurst` LLVM-12 execution.

Every assembly name `FerramAerospaceResearch.dll`, `FerramAerospaceResearch.Base.dll`, and `ferramGraph.dll`, `KSPAssembly` identity `FerramAerospaceResearch` `0.17`, and `GameData/FerramAerospaceResearch/` layout stays unchanged so existing FAR-aware mods, Harmony transpilers, and `:NEEDS[FerramAerospaceResearch]` patches work as a direct drop-in replacement.

| Property | Value |
|---|---|
| Upstream base | `KSPModStewards/Ferram-Aerospace-Research` `v0.17.0.0` (`c27d4be7`) |
| Target game | Kerbal Space Program 1.12.5 on `.NET Framework 4.8` |
| Required dependencies | `ModuleManager`, `ModularFlightIntegrator` `1.0+`, `KSPCommunityFixes` `1.36.0+` |
| Recommended accelerator | `000_KSPBurst` `1.7.4+` via `GameData/FerramAerospaceResearch/KSPBurst.cfg` |
| Burst kernel isolation | All `[BurstCompile]` kernels live in `FerramAerospaceResearch.Base` with zero `Assembly-CSharp` dependency |
| Verification suite | `487 / 487` offline unit tests in `KspTests/FerramAerospaceResearch.UnitTests/` |

## Four-phase performance overhaul

```mermaid
flowchart TB
    P1[Phase 1: Zero-GC Hot Paths\nstackalloc WingDownwash, pooled PredictionCall,\nvacuum and dry-air early-outs]
    P2[Phase 2: Flat Value-Type Voxels\n12-byte VoxelCell structs, lock-free rasterization,\nBurst TransformBasis and RasterizeMeshTriangles]
    P3[Phase 3: Batch Body and Wing Aero\nVesselAeroBatch baked per voxel swap,\nEvaluateFlightBatch, EvaluatePredictionBatch, WingBurstKernels]
    P4[Phase 4: Burst BVH Hydrodynamics\n32-byte DFS BvhNode, O of T_a log T_b contacts,\nSutherland-Hodgman hydrostatic clipping]
    API[Extended FARAPI\nTryGetVesselFlightTelemetry, SnapshotVersion,\n4-slot prediction ring, TryEvaluateEditorAero]

    P1 --> P2 --> P3 --> P4 --> API
```

### Phase 1. Zero-GC hot paths, early-outs, and math caching

- **Zero-allocation downwash and prediction pooling.** Replaces `new double[z.Length]` inside `WingDownwash.Table.At` with `stackalloc`, cutting `25.5 MB` and `41` Gen0 collections per `10,000` calls to `0` GC. Pools per-slot `PredictionCall`, `FARCenterQuery`, and `WingSolve` scratch buffers inside `FARVesselAero` and `SimThreadContext` at `48.9 ns/op` and `0 B` allocated.
- **Vacuum, packed, and dry-air early-outs.** Short-circuits idle checks across `ModularFlightIntegratorRegisterer`, `FARVesselAero`, `FARAeroPartModule`, `FARControllableSurface`, `RealChuteFAR`, `PhysicsCalcs`, and `FlightGUI` when vessels are packed, in vacuum, or above water.
- **Compiled reflection and hoisted math.** Replaces per-frame reflection in `Propwash` and `StockRotors` with compiled delegates and vessel caches, adds `!FARAtmosphere.IsCustom` fast paths, caches `PlanarCarryover` per slot, hoists `Math.Pow` in `WingAerodynamicCenter`, and unrolls `PartHydrodynamics.SeaReaches`.

### Phase 2. Flat value-type voxels and Burst mesh rasterization

- **Pointer-free 12-byte `VoxelCell` chunks.** Replaces `512` heap-allocated `PartSizePair8Bit` objects per chunk with flat value-type `VoxelCell[512]` arrays indexed by compact `ushort partIdx`, removing global `lock (voxelChunks)` contention and per-voxel dictionary lookups.
- **Burst voxel kernels and lazy pools.** Moves mesh transform and triangle rasterization into `FerramAerospaceResearch.Base/Geometry/Voxel/VoxelBurstKernels.cs` via `TransformBasis` and `RasterizeMeshTriangles`. `SolidifyLoop` reuses a pooled `SweepWorkspace`, `VehicleVoxel.VoxelSetup` allocates chunks lazily to save `40` to `52 MB` of idle RAM, `DebugVoxelMesh.Create` defers until `VisualizeVoxel()` is requested, and `VoxelizationThreadpool.ScrubWorkerStack()` clears `2 KB` of worker stack after each task so Boehm GC never pins unloaded vessels or meshes.

### Phase 3. Batch body aero, predictions, and supersonic wing kernels

- **`VesselAeroBatch` and Burst evaluation.** Bakes vessel aero sections and parts once per voxel swap, snapshot capture, or editor sweep in `FerramAerospaceResearch/FARAeroComponents/VesselAeroBatch.cs`, executing single-pass `EvaluateFlightBatch` and `EvaluatePredictionBatch` in `AeroSectionBurstKernels.cs` alongside `PlanarCarryover` and `SupersonicPressureDiff` in `WingBurstKernels.cs`. Parts with a custom `AeroForceModifier` fall back automatically to the managed path.
- **Thread-safe `ExactCurve` segments.** Pre-packs `BurstCurveSegment[]` arrays to avoid Unity `FloatCurve` interop during `BuildPrandtlMeyerCurves` and adds a constant `1.2f` subsonic `Mach 0` to `0.3` cross-flow drag shortcut.

### Phase 4. Burst BVH and hydrodynamics acceleration

- **Cache-aligned iterative BVH.** `HydroBatchTypes.cs` and `BvhBurstKernels.cs` pack `32`-byte DFS `BvhNode` and `40`-byte leaf-ordered `BvhTri` buffers with iterative construction, thread-safe `stackalloc` `AnyHit` and `NearestHit`, and `O(T_a log T_b)` `ComputeContacts` replacing quadratic triangle-pair loops.
- **Burst hydrostatic integration.** `HydroBurstKernels.cs` runs `TransformAndComputeDepths`, Sutherland-Hodgman `ClipAndIntegrateHydrostatics`, and `math.tanh` `SumHydrostaticFans`. `PartHydrodynamics` removes `12` per-part scratch arrays, halves `Rigidbody` queries, and caches `HoldStockDisplacement()` for dry parts below `5 km`.

## Recorded benchmarks

Measured in `.NET 4.8 x64 Release` via `PerformanceBenchmarks.cs` (`FAR_BENCHMARK=1`) on the managed fallback path prior to in-game `KSPBurst` LLVM-12 AVX2 native compilation:

| Benchmark | Upstream baseline | FARRedux | Result |
|---|---:|---:|---|
| `VoxelChunk_Alloc1000_512kVoxels` | `48.49 ms`, `24,173.6 KB`, `GC(12/6/2)` | `2.25 ms`, `6,137.4 KB`, `GC(2/0/0)` | `21.5x` faster, `-74.6%` RAM, zero Gen1/2 GC |
| `VoxelChunk_Clear1000_512kVoxels` | `1.92 ms` | `1.10 ms` | `1.75x` faster via `Array.Clear` |
| `VoxelChunk_WriteAndGetSize_512k` | `21.24 ms` | `10.38 ms` | `2.05x` faster plus lock-free multi-threading |
| `WingDownwash_SupersonicGradient_10k` | `24.21 ms`, `25,544.3 KB`, `GC(41/0/0)` | `0.8 KB` floor, `GC(0/0/0)` | `-100%` heap churn, zero GC |
| `Wing_PlanarCarryover_10k` | `7.28 ms` | `4.35 ms` | `-40.2%` runtime, zero GC |
| `TriangleBvh_Build_4096Tris` | `14.14 ms`, `487.2 KB` | `1.77 ms`, `240.8 KB` | `8.0x` faster, `-50.6%` RAM, zero GC |
| `AeroBatch_Flight_400Entries_x100` | Managed per-section loop | `252.3 us/tick`, `0.0 KB`, `GC(0/0/0)` | Single-pass native Burst kernel target |
| `AeroBatch_Predict_400Entries_x100` | Managed per-section loop | `500.5 us/pred`, `0.8 KB`, `GC(0/0/0)` | Lock-free multi-slot prediction |
| `Hydro_ComputeContacts_512x512` | `O(T_a * T_b)` ~262k checks | `275.4 us`, `0.8 KB`, `GC(0/0/0)` | `O(T_a log T_b)` BVH contact detection |
| `Hydro_GatherClip_512Tris_x100` | Managed per-triangle loop | `180.5 us/tick`, `0.8 KB`, `GC(0/0/0)` | Burst Sutherland-Hodgman hydrostatics |
| `Hydro_SumFans_1000Fans_x100` | Managed fan loop | `28.2 us/tick`, `0.8 KB`, `GC(0/0/0)` | Burst `math.tanh` fan summation |
| `SimThreadContext_PredictCycle_100k` | Per-call allocation | `4.89 ms` (`48.9 ns/op`), `0 B` | Pooled per-slot `PredictionCall` |

## Extended FARAPI endpoints

FARRedux adds six static `FARAPI` methods consumed via soft reflection by `VectorHUD`, `VectorTrajectories`, and `VectorAeroLab`:

| Endpoint | Purpose |
|---|---|
| `TryGetVesselFlightTelemetry(Vessel, out ias, eas, dynPres, aoa, sideslip, cl, cd, refArea, stallFrac, termVel, ballisticCoeff, tsfc, out statusCode)` | Single zero-allocation flight telemetry batch returning `statusCode` from `0` Nominal through `4` MajorStall. |
| `ToggleFlightGUI(bool? visible = null)` and `IsFlightGUIVisible()` | Controls FAR FlightGUI visibility synchronized with the stock AppLauncher button. |
| `VesselAeroSnapshotVersion(Vessel)` | `O(1)` monotonic snapshot version counter so trajectory predictors avoid redundant `FARVesselSnapshot` captures. |
| `FARVesselAero` 4-slot prediction memo | Upgrades the single-entry prediction memo to a 4-slot ring buffer `SimMemoSlots = 4` for multi-point predictors. |
| `IsEditorAeroReady()` and `EditorVoxelVersion()` | Reports VAB and SPH voxelization readiness and change counter. |
| `TryEvaluateEditorAero(body, altitude, mach, alphaDeg, betaDeg, pitch, yaw, roll, comOverride, useComOverride, out forceKN, torqueKNm, cl, cd, cm, cn, cRoll, refArea, refMac, refSpan)` | Evaluates exact voxelized VAB and SPH aerodynamics with optional `InstantConditionSim.CoMOverride` without mutating craft propellant tanks. |

## Drop-in compatibility

- Preserves `FARWingAerodynamicModel.OnRescale(float)` for TweakScale Rescaled Harmony transpilers.
- Registers only `FerramAerospaceResearch.Base` in `KSPBurst.cfg` to avoid `Scale_Redist` Burst conflicts.
- Compatible with `VectorHUD`, `VectorTrajectories`, `VectorAeroLab`, `StarshipFlaps`, `Trajectories`, `MechJeb2`, `B9_Aerospace_ProceduralWings`, `kOS`, and `AtmosphereAutopilot`.

## Installation

1. Remove any prior `GameData/FerramAerospaceResearch/` installation.
2. Install `ModuleManager`, `ModularFlightIntegrator`, and `KSPCommunityFixes` `1.36.0` or newer. Installing `000_KSPBurst` `1.7.4` or newer enables native LLVM-12 Burst compilation.
3. Download the latest release archive from [GitHub Releases](https://github.com/rafonium/FARRedux/releases) and extract `FerramAerospaceResearch` into `GameData/`.

```text
GameData/
└── FerramAerospaceResearch/
    ├── Assets/
    ├── Localization/
    ├── PluginData/
    ├── Plugins/
    │   ├── FerramAerospaceResearch.dll
    │   ├── FerramAerospaceResearch.Base.dll
    │   └── ferramGraph.dll
    ├── RealChuteLite/
    ├── Textures/
    ├── KSPBurst.cfg
    ├── FAR.version
    └── *.cfg
```

## Building from source

Compiles `FerramAerospaceResearch.sln` on `.NET Framework 4.8` with `LangVersion 10` and `KSPBuildTools 1.1.1`.

From the `ksp-mod-dev` workspace root:

```powershell
.\ksp-dev.cmd build FARRedux -Configuration Release
```

## Upstream credits and license

FARRedux is a fork of [Ferram Aerospace Research Continued](https://github.com/KSPModStewards/Ferram-Aerospace-Research). Full credit for the original aerodynamic simulation goes to Michael Ferrara `ferram4`, `dkavolis`, `KSPModStewards`, and contributors `a.g.`, `stupid_chris`, `Taverius`, `Tetryds`, `sarbian`, `ialdabaoth`, `Regex`, `DaMichel`, `Duxwing`, `Majiir`, and `blizzy78`.

Licensed under the [GNU General Public License v3.0](LICENSE), matching upstream Ferram Aerospace Research. `StringBuilderExtNumeric.cs` retains its upstream Virindi and Gavin Pugh zlib notice.
