using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Reflection;
using System.Threading;
using ferram4;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARPartGeometry;
using FerramAerospaceResearch.Geometry.Voxel;
using FerramAerospaceResearch.Threading;
using Unity.Mathematics;
using UnityEngine;
using Xunit;
using Xunit.Abstractions;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// Reproducible offline micro-benchmarks for FAR Redux optimization phases.
    /// Skipped during regular unit-test runs unless FAR_BENCHMARK=1 is set in the environment.
    /// Measures wall-clock duration, per-operation microseconds, and approximate managed heap allocations.
    /// </summary>
    [Trait("Category", "Benchmark")]
    [Collection(Gas.Collection)]
    public class PerformanceBenchmarks
    {
        private readonly ITestOutputHelper output;

        public PerformanceBenchmarks(ITestOutputHelper output)
        {
            this.output = output;
        }

        private static bool BenchmarksEnabled =>
            string.Equals(Environment.GetEnvironmentVariable("FAR_BENCHMARK"), "1", StringComparison.Ordinal);

        static PerformanceBenchmarks()
        {
            try
            {
                AppDomain.MonitoringIsEnabled = true;
            }
            catch
            {
                // Ignored if runtime disallows AppDomain monitoring
            }
        }

        private void Measure(string name, int warmupIters, int measuredIters, Action body)
        {
            for (int i = 0; i < warmupIters; i++)
                body();

            GC.Collect();
            GC.WaitForPendingFinalizers();
            GC.Collect();
            long memBefore = GC.GetTotalMemory(true);

            int g0Before = GC.CollectionCount(0);
            int g1Before = GC.CollectionCount(1);
            int g2Before = GC.CollectionCount(2);
            long allocBefore = AppDomain.MonitoringIsEnabled
                                   ? AppDomain.CurrentDomain.MonitoringTotalAllocatedMemorySize
                                   : memBefore;

            var sw = Stopwatch.StartNew();
            for (int i = 0; i < measuredIters; i++)
                body();
            sw.Stop();

            long allocAfter = AppDomain.MonitoringIsEnabled
                                  ? AppDomain.CurrentDomain.MonitoringTotalAllocatedMemorySize
                                  : GC.GetTotalMemory(false);
            int g0 = GC.CollectionCount(0) - g0Before;
            int g1 = GC.CollectionCount(1) - g1Before;
            int g2 = GC.CollectionCount(2) - g2Before;

            double totalMs = sw.Elapsed.TotalMilliseconds;
            double usPerIter = totalMs * 1000.0 / measuredIters;
            long deltaBytes = Math.Max(0L, allocAfter - allocBefore);
            double kbPerIter = deltaBytes / 1024.0 / measuredIters;

            string line = string.Format(
                CultureInfo.InvariantCulture,
                "[BENCH] {0,-40} | iters={1,3} | {2,8:F2} ms | {3,9:F2} us/op | alloc={4,9:F1} KB/op | GC=({5}/{6}/{7})",
                name, measuredIters, totalMs, usPerIter, kbPerIter, g0, g1, g2);
            output.WriteLine(line);
            Console.WriteLine(line);
        }

        [SkippableFact]
        public void RunAllBaselines()
        {
            Skip.IfNot(BenchmarksEnabled, "Set FAR_BENCHMARK=1 to execute performance benchmarks.");
            UnityRuntime.Require();

            double sink = 0;

            // 1. VoxelChunk pool creation (1,000 chunks = 512,000 PartSizePair8Bit objects)
            var priorities = new Dictionary<Part, VoxelOwnerRank>(ObjectReferenceEqualityComparer<Part>.Default);
            VoxelChunk[] chunks = null;
            Measure("VoxelChunk_Alloc1000_512kVoxels", 1, 3, () =>
            {
                chunks = new VoxelChunk[1000];
                for (int i = 0; i < chunks.Length; i++)
                    chunks[i] = new VoxelChunk(0.1, Vector3d.zero, 0, 0, 0, priorities, true);
            });

            // 2. VoxelChunk ClearChunk across 1,000 chunks (512,000 voxels)
            Measure("VoxelChunk_Clear1000_512kVoxels", 2, 20, () =>
            {
                for (int i = 0; i < chunks.Length; i++)
                    chunks[i].ClearChunk();
            });

            // 3. VoxelChunk write + GetSize hot loop (512,000 voxels, 8-bit subvoxel, new flat value-type path)
            Measure("VoxelChunk_WriteAndGetSize_512k", 2, 10, () =>
            {
                double sum = 0;
                for (int c = 0; c < chunks.Length; c++)
                {
                    VoxelChunk ch = chunks[c];
                    for (int v = 0; v < 512; v++)
                    {
                        ch.SetVoxelPointByPartIndex(v, 0, (byte)(128 + (v & 127)), VoxelPlane.XUp);
                        sum += ch.GetVoxelSizeGlobalIndex(v);
                    }
                }
                sink += sum;
            });

            // 4. SectionShape sweep across 200 cross-sections (24x24 cells each)
            var shape = new SectionShape(null, 64);
            Measure("SectionShape_200Sections_24x24", 1, 5, () =>
            {
                double acc = 0;
                for (int s = 0; s < 200; s++)
                {
                    shape.Reset();
                    for (int x = -12; x < 12; x++)
                    {
                        for (int y = -12; y < 12; y++)
                        {
                            if (x * x + y * y <= 144)
                                shape.Add(null, new Vector3(x, y, 0), 0.85);
                        }
                    }
                    shape.Finish(0.1, 0.01, out double xLo, out double xHi, out double yLo, out double yHi,
                                 out double bx, out double by, out double area);
                    acc += xLo + xHi + yLo + yHi + bx + by + area;
                }
                sink += acc;
            });

            // 5. VehicleAerodynamics GaussianSmoothCrossSections + NearFieldCp (250 sections)
            MethodInfo smoothMethod = typeof(VehicleAerodynamics).GetMethod(
                "GaussianSmoothCrossSections", BindingFlags.NonPublic | BindingFlags.Static);
            Assert.NotNull(smoothMethod);
            var sections = new VoxelCrossSection[250];
            var areas = new double[250];
            var derivs = new double[250];
            for (int i = 0; i < 250; i++)
            {
                double t = i / 249.0;
                double a = Math.Sin(t * Math.PI) * 12.0;
                sections[i].area = a;
                areas[i] = a;
                derivs[i] = -12.0 * Math.PI * Math.PI * Math.Sin(t * Math.PI) / (25.0 * 25.0);
            }
            Measure("VehicleAero_SmoothAndNearField_250", 2, 10, () =>
            {
                smoothMethod.Invoke(null, new object[]
                {
                    sections, 2.0, 0.05, 0.1, 25.0, 0, 249, 2, 2, 0.0, 0.0
                });
                double acc = 0;
                for (int i = 1; i < 249; i++)
                    acc += VehicleAerodynamics.NearFieldCp(areas, derivs, i, 0, 249, 1, 1.732, 0.1);
                sink += acc;
            });

            // 6. WingDownwash SupersonicGradient (10,000 calls - exercises Table.At allocations)
            var planform = new WingDownwash.Planform
            {
                AspectRatio = 2.46,
                Taper = 0.38,
                TanHalfChord = 0.134,
                SemiSpan = 3.285,
                TailRootX = 6.6,
                TailTipX = 6.6 + 0.27 * 1.83,
                TailSpanRatio = 1.83 / 3.285,
                HeightRatio = 2.2 / 3.285
            };
            Measure("WingDownwash_SupersonicGradient_10k", 2, 10, () =>
            {
                double acc = 0;
                for (int i = 0; i < 10000; i++)
                {
                    double mach = 1.2 + (i & 255) * 0.01;
                    acc += WingDownwash.SupersonicGradient(mach, planform);
                }
                sink += acc;
            });

            // 7. PlanarCarryover (10,000 calls - 24-iteration transcendental integral)
            MethodInfo planarCarryover = typeof(FARWingAerodynamicModel).GetMethod(
                "PlanarCarryover", BindingFlags.NonPublic | BindingFlags.Static);
            Assert.NotNull(planarCarryover);
            var planarDel = (Func<double, double, double>)Delegate.CreateDelegate(
                typeof(Func<double, double, double>), planarCarryover);
            Measure("Wing_PlanarCarryover_10k", 2, 10, () =>
            {
                double acc = 0;
                for (int i = 0; i < 10000; i++)
                {
                    double p = 0.3 + (i & 63) * 0.05;
                    acc += planarDel(p, 1.2);
                }
                sink += acc;
            });

            // 8. FARAeroUtil SkinFriction + Supersonic Shock math (50,000 calls)
            double? prevGamma = FARAeroUtil.SimAdiabaticIndexOverride;
            FARAeroUtil.SimAdiabaticIndexOverride = 1.4;
            Thread savedMain = MainThread.Thread;
            PropertyInfo mainThreadProp = typeof(MainThread).GetProperty(nameof(MainThread.Thread));
            mainThreadProp.SetValue(null, Thread.CurrentThread);
            SimThreadContext.PredictionCall pred = SimThreadContext.BeginPrediction(new Vector3d(600, 0, 0));
            pred.AdiabaticIndex = 1.4;
            try
            {
                Measure("AeroUtil_SkinFrictionAndShock_50k", 2, 10, () =>
                {
                    double acc = 0;
                    for (int i = 0; i < 50000; i++)
                    {
                        double m = 1.3 + (i & 127) * 0.02;
                        double re = 1e6 + (i & 1023) * 1e4;
                        acc += FARAeroUtil.SkinFrictionDrag(re, m);
                        acc += FARAeroUtil.CalculateSinWeakObliqueShockAngle(m, 1.4, 0.12);
                        acc += FARAeroUtil.PressureBehindShockCalc(m);
                        acc += FARAeroUtil.MachBehindShockCalc(m);
                    }
                    sink += acc;
                });
            }
            finally
            {
                SimThreadContext.EndPrediction(pred);
                mainThreadProp.SetValue(null, savedMain);
                FARAeroUtil.SimAdiabaticIndexOverride = prevGamma;
            }

            // 9. TriangleBvh Build (4,096 tris) + 20,000 raycasts
            const int rings = 64, segs = 32;
            const int triCount = rings * segs * 2; // 4,096 triangles
            var triA = new Vector3[triCount];
            var triE1 = new Vector3[triCount];
            var triE2 = new Vector3[triCount];
            int idx = 0;
            for (int r = 0; r < rings; r++)
            {
                float y0 = r * 0.25f, y1 = (r + 1) * 0.25f;
                for (int s = 0; s < segs; s++)
                {
                    float a0 = (float)(2 * Math.PI * s / segs);
                    float a1 = (float)(2 * Math.PI * (s + 1) / segs);
                    var v00 = new Vector3(Mathf.Cos(a0), y0, Mathf.Sin(a0));
                    var v10 = new Vector3(Mathf.Cos(a1), y0, Mathf.Sin(a1));
                    var v01 = new Vector3(Mathf.Cos(a0), y1, Mathf.Sin(a0));
                    var v11 = new Vector3(Mathf.Cos(a1), y1, Mathf.Sin(a1));
                    triA[idx] = v00; triE1[idx] = v10 - v00; triE2[idx] = v01 - v00; idx++;
                    triA[idx] = v10; triE1[idx] = v11 - v10; triE2[idx] = v01 - v10; idx++;
                }
            }

            TriangleBvh bvh = null;
            Measure("TriangleBvh_Build_4096Tris", 2, 10, () =>
            {
                bvh = new TriangleBvh(triA, triE1, triE2);
            });

            Measure("TriangleBvh_AnyHit_20kRays", 2, 10, () =>
            {
                int hits = 0;
                for (int i = 0; i < 20000; i++)
                {
                    float ang = i * 0.017f;
                    var o = new Vector3(Mathf.Cos(ang) * 3f, (i % 160) * 0.1f, Mathf.Sin(ang) * 3f);
                    var d = new Vector3(-Mathf.Cos(ang), 0.05f, -Mathf.Sin(ang));
                    if (bvh.AnyHit(o, d, -1))
                        hits++;
                }
                sink += hits;
            });

            // 10. WingAerodynamicCenter transonic evaluation (50,000 calls)
            Measure("WingAC_Transonic_50k", 2, 10, () =>
            {
                double acc = 0;
                for (int i = 0; i < 50000; i++)
                {
                    double mach = 0.65 + (i & 63) * 0.011;
                    acc += WingAerodynamicCenter.FractionOfMac(mach, 3.2, 0.45, 0.35, 0.045);
                }
                sink += acc;
            });

            // 11. SimThreadContext BeginPrediction/EndPrediction pooling (100,000 cycles)
            Thread savedMain2 = MainThread.Thread;
            mainThreadProp.SetValue(null, Thread.CurrentThread);
            try
            {
                Measure("SimThreadContext_PredictCycle_100k", 2, 10, () =>
                {
                    double acc = 0;
                    for (int i = 0; i < 100000; i++)
                    {
                        SimThreadContext.PredictionCall c = SimThreadContext.BeginPrediction(new Vector3d(300, 0, 0));
                        acc += c.Velocity.x;
                        SimThreadContext.EndPrediction(c);
                    }
                    sink += acc;
                });
            }
            finally
            {
                mainThreadProp.SetValue(null, savedMain2);
            }

            // 12. VoxelBurstKernels TransformBasis (16,384 verts) & RasterizeMeshTriangles (4,096 tris)
            var meshVerts = new Vector3[16384];
            var meshOutVerts = new Vector3[16384];
            for (int i = 0; i < meshVerts.Length; i++)
                meshVerts[i] = new Vector3((i & 63) * 0.1f, ((i >> 6) & 63) * 0.1f, (i >> 12) * 0.5f);
            float4x4 xformMat = float4x4.TRS(
                new float3(1f, 2f, 3f),
                quaternion.EulerXYZ(0.26f, 0.52f, 0.79f),
                new float3(1f, 1f, 1f));
            Measure("VoxelKernel_TransformBasis_16kVerts", 2, 20, () =>
            {
                unsafe
                {
                    fixed (Vector3* src = meshVerts)
                    fixed (Vector3* dst = meshOutVerts)
                    {
                        VoxelBurstKernels.TransformBasis((float3*)src, (float3*)dst, meshVerts.Length, ref xformMat,
                                                         out float3 lo, out float3 hi, out _);
                        sink += lo.x + hi.z;
                    }
                }
            });

            var cylVerts = new Vector3[(rings + 1) * segs];
            var cylTris = new int[triCount * 3];
            for (int r = 0; r <= rings; r++)
            {
                float y = r * 0.25f;
                for (int s = 0; s < segs; s++)
                {
                    float a = (float)(2 * Math.PI * s / segs);
                    cylVerts[r * segs + s] = new Vector3(Mathf.Cos(a) + 2f, y + 1f, Mathf.Sin(a) + 2f);
                }
            }
            int ti = 0;
            for (int r = 0; r < rings; r++)
            {
                for (int s = 0; s < segs; s++)
                {
                    int sNext = (s + 1) % segs;
                    int v00 = r * segs + s, v10 = r * segs + sNext;
                    int v01 = (r + 1) * segs + s, v11 = (r + 1) * segs + sNext;
                    cylTris[ti++] = v00; cylTris[ti++] = v10; cylTris[ti++] = v01;
                    cylTris[ti++] = v10; cylTris[ti++] = v11; cylTris[ti++] = v01;
                }
            }
            var writeBuf = new VoxelWrite[16384];
            double3 rastCorner = new double3(0, 0, 0);
            Measure("VoxelKernel_Rasterize_4096Tris", 2, 10, () =>
            {
                double area = 0, axisArea = 0;
                int totalWrites = 0;
                int start = 0;
                unsafe
                {
                    fixed (Vector3* vPtr = cylVerts)
                    fixed (int* tPtr = cylTris)
                    fixed (VoxelWrite* wPtr = writeBuf)
                    {
                        while (start < cylTris.Length)
                        {
                            int next = VoxelBurstKernels.RasterizeMeshTriangles(
                                (float3*)vPtr, tPtr, start, cylTris.Length,
                                ref rastCorner, 4.0, 64, 96, 64, 1, 255.0,
                                wPtr, writeBuf.Length, out int n,
                                ref area, ref axisArea);
                            totalWrites += n;
                            if (next <= start) break;
                            start = next;
                        }
                    }
                }
                sink += totalWrites + area + axisArea;
            });

            Assert.False(double.IsNaN(sink) || double.IsInfinity(sink));
        }
    }
}
