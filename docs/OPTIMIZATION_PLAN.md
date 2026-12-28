---
title: "FAR Redux Optimization Architecture Plan"
type: plan
description: "Code-verified performance audit, offline baseline benchmarks, and phased optimization roadmap for FAR Redux (KSP 1.12.5)."
status: active
---

# FAR Redux — Optimization Architecture & Roadmap

**Baseline:** `KSPModStewards/Ferram-Aerospace-Research` v0.17.0.0 "Maxwell" (`c27d4be7`, 65,420 lines C# across 236 files).  
**Key finding:** Only **1 file** (`FerramAerospaceResearch.Base/Geometry/Exposure/Renderer.cs:37`) currently uses `[BurstCompile]`. All core voxelization, cross-section sweep, per-tick aero force, wing solver, trajectory prediction, and hydrodynamics loops run in classic Mono C#.

---

## 1. Recorded Offline Baseline Benchmarks

Measured via `FAR_BENCHMARK=1 .\ksp-dev.cmd dotnet test forks\FARRedux\KspTests\FerramAerospaceResearch.UnitTests\FerramAerospaceResearch.UnitTests.csproj --configuration Release --filter "FullyQualifiedName~PerformanceBenchmarks" --logger "console;verbosity=detailed"` (.NET Framework 4.8 x64, Release, `AppDomain.MonitoringTotalAllocatedMemorySize`):

| Benchmark | Time / op | Alloc / op | GC (0/1/2) | Primary Bottleneck Exposed |
|---|---:|---:|---:|---|
| `VoxelChunk_Alloc1000_512kVoxels` | **48.49 ms** | **24,173.6 KB** | 12 / 6 / 2 | 512k individual `PartSizePair8Bit` heap objects (~207 MB / 4.4M objects for default 250k vessel pool) |
| `VoxelChunk_Clear1000_512kVoxels` | **1.92 ms** | 0.4 KB | 0 / 0 / 0 | 512k virtual `PartSizePair.Clear()` calls instead of flat `MemClear`/`Array.Clear` |
| `VoxelChunk_WriteAndGetSize_512k` | **21.24 ms** | 0.8 KB | 0 / 0 / 0 | `lock (voxelPoints)` + virtual `SetPlaneLocation`/`GetSize` (excl. multi-thread contention & `Dictionary` rank lookup) |
| `SectionShape_200Sections_24x24` | **2.19 ms** | 1.6 KB | 0 / 0 / 0 | Per-voxel `Dictionary` lookup + `columns.Sort()` 2×/section |
| `VehicleAero_SmoothAndNearField_250` | **5.16 ms** | 0.8 KB | 0 / 0 / 0 | Pure-math cross-section smoothing & near-field pressure integral |
| `WingDownwash_SupersonicGradient_10k` | **24.21 ms** | **25,544.3 KB** | **41 / 0 / 0** | `WingDownwash.cs:345` `new double[z.Length]` allocating ~2.6 KB/call in hot supersonic loop |
| `Wing_PlanarCarryover_10k` | **7.28 ms** | 0.8 KB | 0 / 0 / 0 | 24-iter transcendental integral called **twice** per wing per tick (`CarryShare` + `SupersonicWingBody`) |
| `AeroUtil_SkinFrictionAndShock_50k` | **12.38 ms** | 0.8 KB | 0 / 0 / 0 | Recomputed transition constants (`Pow`/`Log10`/`Sqrt`) + live `CurrentAdiabaticIndex` delegate overhead |
| `TriangleBvh_Build_4096Tris` | **14.14 ms** | **487.2 KB** | 0 / 0 / 0 | `List<Vector3>` / `List<int>` temporary builders & managed `Vector3` math |
| `TriangleBvh_AnyHit_20kRays` | **13.11 ms** | 0.8 KB | 0 / 0 / 0 | Scalar Mono BVH traversal (Burst SIMD target) |

---

## 2. Architecture Constraints & Non-Negotiable Invariants

1. **Drop-in Mod Compatibility:** Preserve assembly names (`FerramAerospaceResearch`, `FerramAerospaceResearch.Base`, `ferramGraph`), `[KSPAssembly("FerramAerospaceResearch", 0, 17)]`, `GameData/FerramAerospaceResearch/`, and all `FARAPI` public signatures (`Trajectories`, `MechJeb2`, `kOS`, `AtmosphereAutopilot`, `B9_Aerospace_ProceduralWings`, MM `:NEEDS[FerramAerospaceResearch]`).
2. **KSPBurst Assembly Boundary:** All `[BurstCompile]` jobs and `BurstCompiler.CompileFunctionPointer` kernels MUST live in **`FerramAerospaceResearch.Base`** (already references `000_KSPBurst`, `Unity.Burst`, `Unity.Collections`, `Unity.Jobs`, `Unity.Mathematics`, `AllowUnsafeBlocks=true`, zero `Assembly-CSharp` dependency). Unmanaged `NativeArray<T>` buffers must be persistently pooled and deterministically disposed on `OnDestroy`.
3. **ModularFlightIntegrator (MFI) Ordering:** Keep all 6 MFI delegates registered; `ApplyWaterDrag()` runs after `PartBuoyancy.FixedUpdate`; keep `part.DragCubes.SetDrag(...)` active in atmosphere when `ExposedAreaUsesKSPHack` is true; keep `part.dragScalar`/`bodyLiftScalar` consumed & zeroed in `FARAeroPartModule.ApplyForces`; preserve `ModuleAeroSurface` and BDA `MissileLauncher` delegation.
4. **`SimThreadContext` Slot Isolation:** Instance fields on `FARWingAerodynamicModel` (`Cl`, `Cd`, `AerodynamicCenter`, `FinalLiftSlope`, etc.) may ONLY be written on `Slot == 0`. Off-thread predictions (`SnapshotStamp != 0`) and editor sweeps (`InSweep`) must never access Unity `Transform`/`Rigidbody`/`Time`/`Planetarium`. Preserve `BumpSnapshotVersion()` / `BumpGeometryVersion()` pairs and sequential `_wingAerodynamicModel` evaluation order.
5. **TweakScale Rescaled Harmony Transpiler (`FARWingAerodynamicModel.cs:348-365`):** Do NOT rename `OnRescale(float)` or alter its `MassScale` lookup IL.
6. **External Mod Modifiers & Atmosphere Delegates:** Honor `FARAeroPartModule.AeroForceModifier` and custom `FARAtmosphere.IsCustom` delegates; fast-path stock atmosphere when `!FARAtmosphere.IsCustom`.

---

## 3. Phased Optimization Roadmap

### Phase 1 — High-Impact Pure-C# Quick Wins, Early-Outs & Zero-GC Hot Paths (**COMPLETED**)

Implemented and statically verified (0 warnings, 0 errors, `Mono.Cecil` verified, **474/474** offline unit tests passing):
- **Measured Offline Deltas:**
  - `WingDownwash_SupersonicGradient_10k`: **25,544.3 KB / 41 Gen0 GCs → 0.8 KB (harness floor) / 0 GCs** (`stackalloc` in `WingDownwash.Table.At`).
  - `SimThreadContext_PredictCycle_100k`: **4.89 ms / 100k cycles (48.9 ns/op), 0 B allocated / 0 GCs** (pooled per-slot `PredictionCall`).
  - `FARVesselAero` predictions (`SimulateAeroPropertiesAt`, `SimulateSnapshot`, `SimulateWings`): per-slot pooled `FARCenterQuery` + grow-only flat `WingSolve` buffers (eliminates ~15 + `N_wings` allocations per trajectory step).
  - Live-flight hot-path wins (verified by static review + unit tests; live frame-time verification pending in KSP): vacuum/packed/dry-air early-outs in `ModularFlightIntegratorRegisterer`, `FARVesselAero`, `FARAeroPartModule` (`Update` + `WaterTearsOff`), `FARControllableSurface`, `RealChuteFAR`, `PhysicsCalcs`, `FlightGUI`; compiled delegates + vessel caching in `Propwash` & `StockRotors`; `!IsCustom` fast-paths in `FARAtmosphere` & `FARAeroUtil.CurrentAdiabaticIndex`; per-slot `PlanarCarryover` cache; `FARAeroSection` loop hoisting + `in PartData`; `FARMathUtil` non-generic `Clamp` overloads; `WingAerodynamicCenter` hoisted `Math.Pow`; `FARWingInteraction` `EffectiveUpstreamInfluence <= 0` early-out; `PartHydrodynamics.SeaReaches` unrolled + trig table.

*(Checklist of completed Phase 1 targets below:)*

Targets immediate FPS stability, vacuum/orbit overhead elimination, and steady-state GC removal with zero behavioral change.

1. **Zero-GC Hot-Path Fixes:**
   - `LEGACYferram4/WingDownwash.cs:345` (`Table.At`): replace `new double[z.Length]` with `stackalloc double[z.Length]` (`z.Length <= 8`). **Expected:** `25.5 MB → 0 KB`, eliminates 41 Gen0 GCs per 10k calls.
   - `FARAeroComponents/PartHydrodynamics.cs:1872` (`SeaReaches`): unroll 2 corner checks (removes `new[] { a + e1, a + e2 }`).
   - `FARAeroComponents/StockRotors.cs:226` & `Propwash.cs:48-55`: cache compiled getter delegates per `Type` (eliminates per-tick reflection & float/double boxing) and cache propeller list per vessel rebuild (O(1) early-out on 0-propeller vessels).
   - `FARVesselAero.cs:424, 524-615` (`SimulateAeroPropertiesAt` / `SimulateWings` / `WingSolve`): pool reusable per-slot `FARCenterQuery`, `PredictionCall`, and `WingSolve` scratch buffers; precompute static wing dependency graph (`sources[][]`) on voxel swap / snapshot capture instead of allocating `Dictionary` + 2× `List` + `N_wings` `ToArray()` per `Trajectories` step.

2. **Vacuum, Packed, Landed, and Dry-Air Early-Outs:**
   - `ModularFlightIntegratorRegisterer.cs:110-149` (`UpdateAerodynamics`): early-out when `part.atmDensity <= 0 && part.submergedPortion <= 0` (zero drag/lift/q once on vacuum entry).
   - `FARVesselAero.cs:293-365`: add `vessel.packed` early-out; guard `WaterTearsOff` (`L345-358`) to skip dry parts (`part.submergedPortion <= 0 && m.WaterDragSmoothed <= 0`).
   - `FARControllableSurface.cs:760-801`: skip deflection/animation when `vessel.packed`; only call `CheckFieldVisibility()` when mode flags change or PAW is open.
   - `FARAeroPartModule.cs:594-620` (`Update`): remove per-part render-frame overhead when AeroViz is off (drive tint updates from `FlightGUI` only when active/clearing).
   - `FARWingAerodynamicModel.cs:1783-1796` (`Update`): skip/disable render-frame polling in flight unless `updateMassNextFrame` is flagged.
   - `RealChuteFAR.cs:1051-1143`: skip stowed/unstaged chute physics work in vacuum or when packed.
   - `PhysicsCalcs.cs:252-360` & `FlightGUI.cs:251-263`: cache engine/intake lists per vessel rebuild, skip inactive-vessel `GetConnectedResourceTotals` scans when unneeded, and fix static `frameCountForSaving` per-instance bug.

3. **Redundant Math & Interop Elimination:**
   - `FARAeroUtil.cs:118-138` & `FARAtmosphere.cs:258`: fast-path `!FARAtmosphere.IsCustom` (skip `DelegateDispatcher.Invoke` `try/catch`); cache `CurrentAdiabaticIndex` once per vessel/wing tick and pass `gamma` explicitly into supersonic shock/PM helpers.
   - `FARWingAerodynamicModel.cs:2748, 2792-2800`: cache `PlanarCarryover` / `WingBodyLift` per wing (or per `WingGroup`) per tick so it runs once instead of twice (~96 transcendentals saved/wing/tick).
   - `FARAeroUtil.cs:737-749` & `WingAerodynamicCenter.cs:124, 149`: precompute static transition Reynolds constants and `tc^(1/3)` / `tc^(2/3)`; add non-generic `FARMathUtil.Clamp(double/float)` overloads and fast `NearlyEqual(0)`.
   - `FARAeroSection.cs:714-1017`: hoist section-invariant work (`SupersonicBodyLoadAt`, `PowerOffBaseDrag`, `SupersonicBaseDrag`/`BasePlumes.Running`, `fade`) outside `foreach (PartData)` and pass `PartData` by `in`/ref.
   - `FARWingInteraction.cs:900-985, 1098, 1345`: early-out `CalculateEffectsOfUpstreamWing` when `EffectiveUpstreamInfluence == 0`; reuse cached per-tick wing velocity/AoA instead of re-calling `GetVelocity()` + wind + `Asin` per neighbor.
   - `ModularFlightIntegratorRegisterer.cs` + `FARAeroPartModule.cs`: cache `FARAeroPartModule` lookup per MFI part; reuse MFI velocity/wind and drop duplicate `.normalized` + `worldToLocalMatrix` interop in `ProjectedAreaWorld`.
   - `VesselIntakeRamDrag.cs:197-244`: skip `srf_velocity.normalized` when 0 intakes and skip `ApplyIntakeDrag` when `currentRamDrag == 0`.

---

### Phase 2 — Voxel Storage, Geometry & Rasterization Overhaul + `KSPBurst` (**COMPLETED**)

Implemented and statically verified (0 warnings, 0 errors, `Mono.Cecil` verified, **478/478** offline unit tests including 5,000-trial `VoxelCell` 8-bit/4-bit bit-equivalence, `TransformBasis`, and `RasterizeMeshTriangles` chunked-flush tests passing):
- **Measured Offline Deltas (Phase 0 Baseline → Phase 2, .NET 4.8 Release x64):**
  - `VoxelChunk_Alloc1000_512kVoxels`: **48.49 ms → 2.25 ms (~21.5× faster)**, **24,173.6 KB → 6,137.4 KB (-74.6% RAM)**, **`GC=(12/6/2)` → `GC=(2/0/0)`** (0 Gen1/Gen2 GCs; 512k heap `PartSizePair8Bit` objects with 1M GC pointers → 1k pointer-free flat `VoxelCell[512]` arrays).
  - `VoxelChunk_Clear1000_512kVoxels`: **1.92 ms → 1.10 ms (1.75× faster)** via `Array.Clear`.
  - `VoxelChunk_WriteAndGetSize_512k`: **21.24 ms → 10.38 ms (2.05× faster)** single-threaded, plus eliminates global `lock (voxelChunks)` serialization across worker threads and `Dictionary<Part, VoxelOwnerRank>` lookups via compact `ushort partIdx` + `Volatile.Read` 1D `flatChunks` + `ApplyWriteBatch`.
  - `VoxelKernel_TransformBasis_16kVerts`: **103.8 µs / 16k verts, 0.0 KB alloc** (`[BurstCompile]` function pointer in `FerramAerospaceResearch.Base`).
  - `VoxelKernel_Rasterize_4096Tris`: **4.06 ms / 4,096 tris, 0.8 KB floor, 0 GC** (`[BurstCompile]` function pointer in `FerramAerospaceResearch.Base`, lockless triangle math with `sqrMagnitude <= 0.25f` early rejects).
  - `SolidifyLoop`: replaced `SweepPlanePoint[,]` heap class, `HashSet`, and LINQ `.Any(...)` with pooled zero-GC flat `SweepWorkspace`.
  - `CrossSectionData` & `SectionShape`: flat per-section `SideAreaAccum[]` + precomputed `bool[] partExcluded` + `SectionShape.AddUnchecked` + precomputed matrix rows (zero per-voxel dictionary lookups).
  - Registered `FerramAerospaceResearch.Base` via `GameData/FerramAerospaceResearch/KSPBurst.cfg` (`KSPBURST_ASSEMBLY`) so KSPBurst 1.7.4+ actually compiles all FAR Redux Burst jobs & function pointers with LLVM-12 `-O3` AVX2/SSE4 in KSP without hitting `Scale_Redist`.

*(Checklist of Phase 2 targets below:)*

Eliminates the 4.4M-object Boehm GC tax and multi-thread lock contention during voxelization.

1. **Flat Value-Type / Unmanaged Voxel Storage (`VoxelChunk.cs` + `FerramAerospaceResearch.Base`):**
   - Replace `PartSizePair[]` (512 heap `PartSizePair8Bit` objects per chunk with `Part` & `Part wing` GC references) with flat value/unmanaged arrays indexed by compact `ushort partIndex` (mapped via a single `Part[] partTable` per `VehicleVoxel`):
     - Per voxel: `ushort partIdx`, `ushort wingIdx`, `byte ownerLoc`, `byte wingLoc`, 6 bytes plane locs (or 4-bit packed for low-res) = **12 bytes/voxel** vs ~48 bytes + 16-byte Mono header + 2 GC references.
     - Replaces `Dictionary<Part, VoxelOwnerRank>` lookups on every voxel write with O(1) `partRanks[partIdx]` array indexing.
     - Replaces 512k virtual `Clear()` calls with `Array.Clear` / `UnsafeUtility.MemClear`.
     - **Expected:** 75%+ RAM reduction (~207 MB → ~50 MB or lazy-allocated), **4.4M managed heap objects → ~10 flat arrays**, zero per-voxel Boehm GC tracing.

2. **Eliminate Global Lock Contention & `SolidifyLoop` LINQ (`VehicleVoxel.cs`):**
   - Remove per-voxel `lock (voxelChunks)` on existing chunks (`VehicleVoxel.cs:1711-1752`) and replace per-chunk locking with lock-free/per-thread or Burst-scheduled chunk rasterization.
   - Replace `SolidifyLoop`'s `SweepPlanePoint` heap class + `HashSet<SweepPlanePoint>` + `neighboringSweepPlanePts.Any(...)` LINQ (`VehicleVoxel.cs:2639`) with flat `struct` sweep grid + `int[]` queue + bitmask active set.
   - Replace `p1TestPt.magnitude <= RC` / `DistanceFromSide` `Sqrt` calls with `sqrMagnitude <= 0.25f` early rejects before taking `Sqrt`.

3. **Burst-Compiled Voxel Rasterizer & Cross-Section Sweep (`FerramAerospaceResearch.Base`):**
   - Move `GeometryMesh.TransformBasis` (currently running synchronously on main thread in `GeometryPartModule.cs:695`, with `rootOrg.inverse` recomputed per mesh!), `VoxelShellTrianglePerpX/Y/Z`, `SolidifyVoxel`, and `CrossSectionData` into `[BurstCompile]` jobs / function pointers operating on `NativeArray` vertex/index/voxel buffers.
   - Pool `VoxelCrossSection.partSideAreaValues` dictionaries instead of allocating 100–300 fresh dictionaries in `EmptyCrossSectionArray` (`VehicleVoxel.cs:116-126`).
   - Add animation-change debouncing and opt-in incremental/dirty-part bounds filtering in `GeometryPartModule` to curb redundant full-vessel revoxelizations from animated mod parts.

---

### Phase 3 — `KSPBurst` Batch Kernel for Per-Tick Body Aero & Predictions (**COMPLETED**)

Implemented and statically verified (0 warnings, 0 errors, `Mono.Cecil` verified, **483/483** offline unit tests including bit-exact `BurstCurveSegment` vs `ExactCurve`, `PlanarCarryover` (`1e-12`), `SupersonicPressureDiff` across 560+ Mach/AoA/sweep/flag regimes (`1e-10`), `EvaluateFlightBatch` across subsonic/transonic/supersonic/hypersonic/slender/Newtonian/faceNormal/baseDrag modes (`1e-4`), and `EvaluatePredictionBatch` vs `SimulatedForceContext` (`1e-4`) passing):

- **New Burst Kernels (`FerramAerospaceResearch.Base/Aero/`, compiled natively by `000_KSPBurst` LLVM-12 in KSP with identical managed fallback offline):**
  - `AeroBatchTypes.cs`: blittable structs (`BurstCurveSegment`, `AeroSectionHeader`, `AeroPartSectionEntry`, `AeroPartKinematics`, `AeroPartForceAccum`, `AeroPredictionPartState`, `AeroPredictionResult`) with zero GC references.
  - `AeroSectionBurstKernels.cs`: `[BurstCompile]` Cdecl function pointers `EvaluateFlightBatch` & `EvaluatePredictionBatch` evaluating all `(section, part)` body aero entries across the entire vessel in one cache-coherent native pass (`CdMaxFlatPlateFromMach` eliminates wasted `sqrt`, prediction reuses computed `velMag`/`velLocalNorm`, respects live `FARDebugValues` flags via per-tick `AeroSectionHeader`).
  - `WingBurstKernels.cs`: `[BurstCompile]` Cdecl function pointers `PlanarCarryover` (24-iter transcendental integral) and `SupersonicPressureDiff` (full diamond airfoil shock-expansion + `CalculateSinWeakObliqueShockAngle` + `ObliqueShockDownstreamMach` + Prandtl-Meyer `BurstCurveSegment` lookups + `DetachedLeadingEdgeShare` + `RayleighPitotTubeStagPressure` in one native call).
- **FAR Flight, Prediction, Snapshot, Sweep & Wing Integration:**
  - `ExactCurve.cs` + `FARAeroUtil.cs` + `FARAeroSection.cs`: pre-packed `BurstCurveSegment[]` built atomically with every `ExactCurve`; `BuildPrandtlMeyerCurves` constructs `ExactCurve` directly from `Keyframe[]` (zero Unity native `FloatCurve` interop, 100% thread-safe).
  - `VesselAeroBatch.cs` + `FARVesselAero.cs` + `FARVesselSnapshot.cs` + `FARAeroPartModule.cs`: baked once on voxel swap (`CalculationCompleted`) and snapshot capture (`CaptureSnapshot`); per-tick flight uploads kinematics once and executes one `EvaluateFlightBatch` call (modded parts with `AeroForceModifier != null` safely routed to managed fallback); `SimulateSnapshot` & `SimulateAeroPropertiesAt` run lock-free across all `SimThreadContext` slots via per-slot header scratch (skipping `InstallSnapshotState` for body modules on the fast path).
  - `InstantConditionSim.cs`: pooled per-slot `FARCenterQuery` (zero per-point allocation) + `VesselAeroBatch.BakeForSweep` for parallel editor heatmap sweeps.
  - `FARWingAerodynamicModel.cs`: wired `GetSupersonicPressureDifference` & `PlanarCarryover` directly to `WingBurstKernels` while keeping managed references (`*Managed`) for regression testing.
- **Measured Offline Deltas (Managed Fallback on .NET 4.8 x64, prior to KSPBurst LLVM-12 AVX2 speedup in KSP):**
  - `Wing_PlanarCarryover_10k`: **7.28 ms (Phase 0) → 4.35 ms (-40.2%)**, 0.8 KB floor, 0 GC.
  - `AeroBatch_Flight_400Entries_x100` (40 sections, 200 parts, 400 entries, all aero flags on): **252.3 µs/tick (0.25 ms/tick)**, **0.0 KB/op**, **GC=(0/0/0)** (projects to ~0.03–0.06 ms/tick under KSPBurst AVX2).
  - `AeroBatch_Predict_400Entries_x100` (full rotated/translated world prediction + `DragPseudoReynolds`): **500.5 µs/prediction**, 0.8 KB floor, **GC=(0/0/0)** (projects to ~0.06–0.12 ms/prediction under KSPBurst AVX2).
  - `Wing_SupersonicPressureDiff_50k_Kernel`: **47.97 ms / 50k** (~0.96 µs/call managed fallback), **0 GC** (consolidates ~35 transcendentals + 6–8 curve evals into a single Burst native call in KSP).

*(Original Phase 3 specification preserved below:)*

1. **Flattened Vessel Aero Buffer (`FerramAerospaceResearch.Base` + `FARVesselAero.cs`):**
   - On voxel swap (`GetNewAeroData`), bake all `FARAeroSection` + `PartData` structs and `FARFloatCurve` keyframes into contiguous persistent `NativeArray` buffers per vessel.
   - Each physics tick (and each `SimulateAeroPropertiesAt` / `SimulateSnapshot` / `PerformanceEnvelopeCalculator` call): upload `(localVel, localAngVel)` per part, execute a single `[BurstCompile]` kernel (`Unity.Mathematics` SIMD + `math.rsqrt`) computing all section forces & torques in one cache-coherent pass, then apply accumulated `(force, torque)` per part.
   - Parts with managed `AeroForceModifier != null` gracefully bypass/post-process on managed path.

2. **Burst Math Kernel for Supersonic Wing Coefficients (Optional Tier 2):**
   - Expose pure-math `BurstCompiler.CompileFunctionPointer` kernels in `FerramAerospaceResearch.Base` for supersonic shock/PM/carryover/downwash math while preserving sequential `_wingAerodynamicModel` ordering and `FARControllableSurface` overrides.

---

### Phase 4 — Hydrodynamics & `TriangleBvh` Acceleration (`PartHydrodynamics.cs` + `TriangleBvh.cs` + `KSPBurst`) (**COMPLETED**)

Implemented and statically verified (0 warnings, 0 errors, `Mono.Cecil` verified, **487/487** offline unit tests including exact brute-force `TriangleBvh` `AnyHit`/`NearestHit` parity, exact O(T_a log T_b) `ComputeContacts` vs brute-force `Inside`/`FacesAgainst` parity, exact Archimedes buoyancy & rim clipping in `GatherTransformAndClip`, and exact `Math.Tanh` parity in `SumHydrostaticFans` passing):

- **New Burst BVH & Hydrodynamics Kernels (`FerramAerospaceResearch.Base/Geometry/Hydro/`):**
  - `HydroBatchTypes.cs`: 32-byte cache-line-aligned DFS pre-order `BvhNode` (2 nodes per 64-byte cache line, implicit left child `node + 1`), contiguous leaf-ordered `BvhTri` (40 bytes, zero `order[]` indirection), `HydroStripSummary`, `HydroGatherOut`.
  - `BvhBurstKernels.cs`: `[BurstCompile]` Cdecl function pointers for iterative zero-recursion `Build`, thread-safe stackalloc `AnyHit` & `NearestHit`, and O(T_a log T_b) `ComputeContacts` (BVH-accelerated `BvhInside` + segment-pruned `BvhFacesAgainst`).
  - `HydroBurstKernels.cs`: `[BurstCompile]` Cdecl function pointers for `TransformAndComputeDepths`, `ClipAndIntegrateHydrostatics` (Sutherland-Hodgman water clipping + exact linear hydrostatic fan integration + rim clipping), and `SumHydrostaticFans` (`math.tanh` transom/step ventilation pass).
- **Managed Hot-Path Fixes:**
  - `TriangleBvh.cs`: rebuilt over `BvhBurstKernels` with `[ThreadStatic]` build scratch (eliminates 6 resizing `List<T>` builders + `.ToArray()` copies + mutable `int[] stack`, making queries 100% thread-safe).
  - `PartHydrodynamics.cs`: replaced O(T_a × T_b) `ContactsWith` (`Inside`/`FacesAgainst`) with single-call `other.OwnBvh().ComputeContacts(...)`; cached `Intake()` per `meshVersion` (O(1) fast exit on non-air-breathing parts); moved `Gather` transform/clip/integration and `SolveHull` hydrostatic fan `tanh` pass to `HydroBurstKernels` (removing 12 per-part heap scratch arrays); halved Unity native `Rigidbody` property calls and quaternion rotations in `VesselLoads()`.
  - `FARAeroPartModule.cs`: cached `HoldStockDisplacement()` inputs to skip redundant `DragCubes` divisions on dry parts below 5 km altitude.
- **Measured Offline Deltas (Phase 0 → Phase 4, Managed Fallback on .NET 4.8 x64, prior to KSPBurst LLVM-12 AVX2 speedup in KSP):**
  - `TriangleBvh_Build_4096Tris`: **14.14 ms → 1.77 ms (~8.0× faster)**, **487.2 KB → 240.8 KB (-50.6% RAM)**, **GC=(0/0/0)**.
  - `Hydro_ComputeContacts_512x512`: **275.4 µs** (0.28 ms vs O(T_a × T_b) 262k brute-force tests), **0.8 KB floor**, **GC=(0/0/0)**.
  - `Hydro_GatherClip_512Tris_x100`: **180.5 µs/tick** (0.18 ms/tick for full 512-tri transform + clip + hydrostatic integration), **0.8 KB floor**, **GC=(0/0/0)**.
  - `Hydro_SumFans_1000Fans_x100`: **28.2 µs/tick** (0.028 ms/tick for 1,000 fans with `math.tanh`), **0.8 KB floor**, **GC=(0/0/0)**.

---

### Post-Phase 4 Polish — Memory, Lifetime & Micro-Overhead Improvements (**COMPLETED**)

Inspired by audit comparison against `KerbalOverEngineering` (`KSP_koe`), integrated cleanly at source level:
- **Lazy On-Demand Voxel Chunk Pool (`VehicleVoxel.VoxelSetup`):** Eliminated eager upfront allocation of `MAX_CHUNKS_IN_QUEUE` chunks on startup/load (saving ~40–52 MB idle RAM until vessels actually voxelize; chunks still recycle up to `MAX_CHUNKS_IN_QUEUE`), and guarded `MAX_CHUNKS_ALLOWED > 0` on early return.
- **Deferred `DebugVoxelMesh.Create` (`VehicleVoxel`):** Defers `RunOnMainThread(() => DebugVoxelMesh.Create(...))` until `VisualizeVoxel()` is actually requested, eliminating unnecessary main-thread synchronization and Unity `GameObject`/`Mesh`/`Material` allocations on every revoxelization; releases `debugVessel` reference in `CleanupVoxel()`.
- **Worker Thread Stack Scrubbing (`VoxelizationThreadpool.ExecuteQueuedVoxelization`):** Clears `task = null` and zeroes 2 KB of worker stack memory via `[NoInlining] ScrubWorkerStack()` immediately after each task so Unity's conservative Boehm GC cannot pin previous vessels/meshes across revoxelizations or scene transitions (while keeping all `VoxelizationThreadpool` fields intact for KOE `FarWorkerLifetime` compatibility).
- **Fast `CheckAeroStressFailure` & Component-Wise `ApplyForces` (`FARAeroPartModule`):** Replaced `Vector3.ProjectOnPlane(partLocalForce, Vector3.up).magnitude` with squared planar comparison `fx*fx + fz*fz > xzLimit*xzLimit` + `double.MaxValue` early-out (verified by `ShouldFailAeroStressMatchesProjectOnPlaneFormula`), and expanded `ApplyForces` drag/lift scaling to scalar floats.
- **Flat Crossflow Mach Shortcut (`AeroSectionBurstKernels.CalculateCrossFlowDrag`):** Added constant-`1.2f` fast path on the verified flat `[0, 0.3]` Mach segment to skip binary search + cubic evaluation during low-AoA flight.

*(Original Phase 4 specification preserved below:)*

1. **Pure-C# Fixes:**
   - Cache `PartHydrodynamics.Intake` per part (`L580-611`), precompute `SeaReaches` 8-ray `cos`/`sin` table, skip dry parts in `VesselLoads` (`L4585-4694`) where rigidbody queries aren't needed, and replace `ContactsWith`'s O(T_a × T_b) brute-force `Inside`/`FacesAgainst` (`L2540-2585`) with existing `TriangleBvh`.
2. **`KSPBurst` Geometry & BVH Kernels:**
   - Port `TriangleBvh` traversal (`AnyHit`/`NearestHit`), `Gather` mesh transform + water-plane clipping + hydrostatic integration, and `SolveHull` strip clipping + `math.tanh` fan pass into `FerramAerospaceResearch.Base` `[BurstCompile]` jobs.

---

## 4. Verification & Profiling Protocol (Every Phase)

1. **Build & PE Verify:** `.\ksp-dev.cmd build FARRedux -Configuration Release` — 0 warnings, 0 errors, `Mono.Cecil` `[VERIFIED]` on all 3 DLLs.
2. **Unit & Regression Gate:** `.\ksp-dev.cmd dotnet test forks\FARRedux\KspTests\FerramAerospaceResearch.UnitTests\FerramAerospaceResearch.UnitTests.csproj --configuration Release` — **100% pass (0 failed)**; add numerical bit-equivalence unit tests comparing Burst/optimized kernels against original formulas.
3. **Benchmark Delta:** Re-run with `FAR_BENCHMARK=1` and record before/after time + allocation deltas in this document.
4. **Live KSP Profiling (Only on Explicit User Approval):** Add an opt-in lightweight `FARReduxProfiler` counter (disabled by default, zero overhead when off) for in-game `FixedUpdate` / voxelization timing verification once deployed and tested in KSP 1.12.5.
