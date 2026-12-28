using System;
using System.Collections.Generic;
using System.Reflection;
using System.Runtime.Serialization;
using ferram4;
using FerramAerospaceResearch.Aero;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.FARPartGeometry;
using Unity.Mathematics;
using UnityEngine;
using Xunit;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// Bit- and numerical-equivalence tests for Phase 3 Burst aero batch kernels and supersonic wing kernels.
    /// </summary>
    [Collection(Gas.Collection)]
    public class AeroBurstKernelTests
    {
        private static readonly MethodInfo CalculateAeroForcesMethod =
            typeof(FARAeroSection).GetMethod("CalculateAeroForces", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo PartDataField =
            typeof(FARAeroSection).GetField("partData", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo PotentialFlowField =
            typeof(FARAeroSection).GetField("potentialFlowNormalForce", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo ViscCrossflowField =
            typeof(FARAeroSection).GetField("viscCrossflowDrag", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo FlatnessField =
            typeof(FARAeroSection).GetField("flatnessRatio", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo InvFlatnessField =
            typeof(FARAeroSection).GetField("invFlatnessRatio", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo DiameterField =
            typeof(FARAeroSection).GetField("diameter", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo HypersonicFwdField =
            typeof(FARAeroSection).GetField("hypersonicMomentForward", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo HypersonicBackField =
            typeof(FARAeroSection).GetField("hypersonicMomentBackward", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo NewtonXLoField =
            typeof(FARAeroSection).GetField("newtonXLo", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo NewtonXHiField =
            typeof(FARAeroSection).GetField("newtonXHi", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo NewtonYLoField =
            typeof(FARAeroSection).GetField("newtonYLo", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo NewtonYHiField =
            typeof(FARAeroSection).GetField("newtonYHi", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo NewtonBreadthXField =
            typeof(FARAeroSection).GetField("newtonBreadthX", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo NewtonBreadthYField =
            typeof(FARAeroSection).GetField("newtonBreadthY", BindingFlags.NonPublic | BindingFlags.Instance);

        private static readonly FieldInfo HasNewtonField =
            typeof(FARAeroSection).GetField("hasNewton", BindingFlags.NonPublic | BindingFlags.Instance);

        [SkippableFact]
        public unsafe void BurstCurveMatchesExactCurveBitForBit()
        {
            UnityRuntime.Require();
            FARAeroSection.GenerateCrossFlowDragCurve();

            var exact = new ExactCurve(new[]
            {
                new Keyframe(0f, 1.2f, 0f, 0f),
                new Keyframe(0.4f, 1.35f, 0.8f, 0.8f),
                new Keyframe(0.9f, 2.05f, 1.5f, -1.2f),
                new Keyframe(1.5f, 1.55f, -0.4f, -0.4f),
                new Keyframe(5.0f, 1.22f, -0.02f, -0.02f),
                new Keyframe(10.0f, 1.2f, 0f, 0f)
            });
            Assert.True(exact.IsExact);

            BurstCurveSegment[] segs = exact.BurstSegments;
            float[] probes = { -2f, 0f, 0.1f, 0.4f, 0.65f, 0.8999f, 0.9f, 1.15f, 1.5f, 3.3f, 5.0f, 9.99f, 10f, 25f, float.NaN };
            fixed (BurstCurveSegment* ptr = segs)
            {
                foreach (float t in probes)
                {
                    float expected = exact.Evaluate(t);
                    float actual = AeroSectionBurstKernels.EvaluateCurve(ptr, segs.Length, t);
                    if (float.IsNaN(expected))
                        Assert.True(float.IsNaN(actual));
                    else
                        Assert.Equal(expected, actual);
                }
            }
        }

        [Fact]
        public void PlanarCarryoverMatchesManagedReference()
        {
            double[] ps = { -0.5, 0.0, 0.01, 0.15, 0.5, 1.0, 2.5, 6.0 };
            double[] qs = { -1.0, 0.0, 0.25, 0.75, 1.5, 4.0 };
            foreach (double p in ps)
            {
                foreach (double q in qs)
                {
                    double expected = FARWingAerodynamicModel.PlanarCarryoverManaged(p, q);
                    double actual = WingBurstKernels.PlanarCarryover(p, q);
                    Assert.Equal(expected, actual, 12);
                }
            }
        }

        [SkippableFact]
        public unsafe void SupersonicPressureDiffMatchesManagedReferenceAcrossRegimes()
        {
            UnityRuntime.Require();

            double[] machs = { 1.05, 1.2, 1.5, 2.0, 3.5, 6.0, 12.0, 20.0 };
            double[] aoas = { 0.0, 0.02, 0.05, 0.12, 0.35, 0.70, -0.25 };
            double[] sweeps = { double.NaN, 0.0, 0.5, 1.732, 4.0 };
            bool[] flags = { false, true };

            bool savedFixes = FARDebugValues.modelFixes;
            bool savedNewton = FARDebugValues.newtonianDetachedWing;

            try
            {
                using (Gas.Gamma(1.4))
                {
                    BurstCurveSegment[] pmMach = FARAeroUtil.GetPrandtlMeyerBurstSegments(
                        out BurstCurveSegment[] pmAngle,
                        out double maxTurnAngle);

                    fixed (BurstCurveSegment* machPtr = pmMach)
                    fixed (BurstCurveSegment* anglePtr = pmAngle)
                    {
                        foreach (bool modelFixes in flags)
                        {
                            FARDebugValues.modelFixes = modelFixes;
                            foreach (bool newtonWing in flags)
                            {
                                FARDebugValues.newtonianDetachedWing = newtonWing;
                                foreach (double m in machs)
                                {
                                    foreach (double aoa in aoas)
                                    {
                                        foreach (double sweep in sweeps)
                                        {
                                            double expected = FARWingAerodynamicModel.GetSupersonicPressureDifferenceManaged(
                                                m, aoa, sweep, 1.4);
                                            double actual = WingBurstKernels.SupersonicPressureDiff(
                                                m, aoa, sweep, 1.4, modelFixes, newtonWing, maxTurnAngle,
                                                machPtr, pmMach.Length, anglePtr, pmAngle.Length);
                                            double tol = 1e-10 * Math.Max(1.0, Math.Abs(expected));
                                            Assert.True(
                                                Math.Abs(expected - actual) <= tol,
                                                $"Mismatch at M={m}, AoA={aoa}, sweep={sweep}, mf={modelFixes}, nw={newtonWing}: expected={expected}, actual={actual}");
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            finally
            {
                FARDebugValues.modelFixes = savedFixes;
                FARDebugValues.newtonianDetachedWing = savedNewton;
            }
        }

        private sealed class RecordingFlightContext : FARAeroSection.IForceContext
        {
            public readonly Dictionary<FARAeroPartModule, Vector3> Velocities =
                new Dictionary<FARAeroPartModule, Vector3>(ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);
            public readonly Dictionary<FARAeroPartModule, Vector3> CoMOffsets =
                new Dictionary<FARAeroPartModule, Vector3>(ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);
            public readonly Dictionary<FARAeroPartModule, Vector3> Forces =
                new Dictionary<FARAeroPartModule, Vector3>(ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);
            public readonly Dictionary<FARAeroPartModule, Vector3> Torques =
                new Dictionary<FARAeroPartModule, Vector3>(ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);

            public Vector3 LocalVelocity(in FARAeroSection.PartData pd)
            {
                return Velocities[pd.aeroModule];
            }

            public void ApplyForce(in FARAeroSection.PartData pd, Vector3 localVel, Vector3 forceVector, Vector3 torqueVector)
            {
                Vector3 com = CoMOffsets[pd.aeroModule];
                Vector3 rad = pd.centroidPartSpace - com;
                Forces[pd.aeroModule] = (Forces.TryGetValue(pd.aeroModule, out Vector3 f) ? f : Vector3.zero) + forceVector;
                Torques[pd.aeroModule] = (Torques.TryGetValue(pd.aeroModule, out Vector3 t) ? t : Vector3.zero) +
                                         Vector3.Cross(rad, forceVector) + torqueVector;
            }
        }

        private sealed class RecordingPredictionContext : FARAeroSection.IForceContext
        {
            public readonly Dictionary<FARAeroPartModule, AeroPredictionPartState> PartStates =
                new Dictionary<FARAeroPartModule, AeroPredictionPartState>(ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);
            public Vector3 WorldVel;
            public float AtmDensity;
            public ExactCurve DragPseudoCurve;
            public readonly FARCenterQuery Center = new FARCenterQuery();

            public Vector3 LocalVelocity(in FARAeroSection.PartData pd)
            {
                AeroPredictionPartState st = PartStates[pd.aeroModule];
                if (st.Valid == 0)
                    return Vector3.zero;
                Matrix4x4 w2l = st.WorldToLocal;
                return w2l.MultiplyVector(WorldVel);
            }

            public void ApplyForce(in FARAeroSection.PartData pd, Vector3 localVel, Vector3 forceVector, Vector3 torqueVector)
            {
                AeroPredictionPartState st = PartStates[pd.aeroModule];
                double tmp = 0.0005 * Vector3.SqrMagnitude(localVel);
                double dynamicPressurekPa = tmp * AtmDensity;

                float pseudoReynolds = AtmDensity * Vector3.Magnitude(localVel);
                float dragPseudo = DragPseudoCurve.Evaluate(pseudoReynolds);
                double dragFactor = dynamicPressurekPa * Math.Max(dragPseudo, 1.0f);
                double liftFactor = dynamicPressurekPa;

                Vector3 localVelNorm = Vector3.Normalize(localVel);
                Vector3 localForceTemp = Vector3.Dot(localVelNorm, forceVector) * localVelNorm;
                Vector3 partLocalForce =
                    localForceTemp * (float)dragFactor + (forceVector - localForceTemp) * (float)liftFactor;

                Quaternion rot = new Quaternion(st.Rotation.value.x, st.Rotation.value.y, st.Rotation.value.z, st.Rotation.value.w);
                Matrix4x4 l2w = st.LocalToWorld;
                Vector3 wf = rot * partLocalForce;
                Vector3 wt = rot * (torqueVector * (float)dynamicPressurekPa);
                if (float.IsNaN(wf.x) || float.IsNaN(wt.x))
                    return;

                Vector3 com = new Vector3(st.CoMOffset.x, st.CoMOffset.y, st.CoMOffset.z);
                Vector3 centroid = l2w.MultiplyPoint3x4(pd.centroidPartSpace - com);
                Center.AddForce(centroid, wf);
                Center.AddTorque(wt);
            }
        }

        private static FARAeroSection BuildSyntheticSection(
            System.Random rng,
            FARAeroPartModule[] modules,
            bool enableSlender,
            bool enableSupBody,
            bool enableNewton,
            bool enableBase)
        {
            FARAeroSection section = FARAeroSection.CreateNewAeroSection();

            // Populate FARFloatCurves (7, 7, 3 control points)
            double[] machPts7 = { 0.0, 0.6, 0.85, 1.0, 1.3, 2.5, 10.0 };
            for (int i = 0; i < 7; i++)
            {
                section.xForcePressureAoA0.SetPoint(i, new Vector3d(machPts7[i], -0.15 - 0.1 * rng.NextDouble(), -0.02));
                section.xForcePressureAoA180.SetPoint(i, new Vector3d(machPts7[i], 0.18 + 0.1 * rng.NextDouble(), 0.02));
            }
            double[] machPts3 = { 0.0, 1.2, 10.0 };
            for (int i = 0; i < 3; i++)
                section.xForceSkinFriction.SetPoint(i, new Vector3d(machPts3[i], 2.5 + rng.NextDouble(), 0.0));

            section.xForcePressureAoA0.BakeCurve();
            section.xForcePressureAoA180.BakeCurve();
            section.xForceSkinFriction.BakeCurve();

            float flatness = (float)(1.0 + rng.NextDouble() * 0.8);
            PotentialFlowField.SetValue(section, (float)(0.2 + rng.NextDouble() * 1.5));
            ViscCrossflowField.SetValue(section, (float)(0.5 + rng.NextDouble() * 2.0));
            FlatnessField.SetValue(section, flatness);
            InvFlatnessField.SetValue(section, 1f / flatness);
            DiameterField.SetValue(section, (float)(1.25 + rng.NextDouble() * 2.5));
            HypersonicFwdField.SetValue(section, (float)(0.3 + rng.NextDouble()));
            HypersonicBackField.SetValue(section, (float)(0.2 + rng.NextDouble()));

            if (enableSlender)
                section.SetSlenderBodyNormalForce((float)(rng.NextDouble() * 2.0 - 0.6));
            if (enableSupBody)
            {
                var loads = new float[FARAeroSection.SupersonicBodyMachs.Length];
                for (int i = 0; i < loads.Length; i++)
                    loads[i] = (float)(rng.NextDouble() * 1.8 - 0.5);
                section.SetSupersonicBodyLoad(loads);
            }
            if (enableNewton)
            {
                float bx = (float)(1.5 + rng.NextDouble() * 2.0);
                float by = (float)(1.5 + rng.NextDouble() * 2.0);
                NewtonXLoField.SetValue(section, (float)(by * (0.65 + rng.NextDouble() * 0.35)));
                NewtonXHiField.SetValue(section, (float)(by * (0.65 + rng.NextDouble() * 0.35)));
                NewtonYLoField.SetValue(section, (float)(bx * (0.65 + rng.NextDouble() * 0.35)));
                NewtonYHiField.SetValue(section, (float)(bx * (0.65 + rng.NextDouble() * 0.35)));
                NewtonBreadthXField.SetValue(section, bx);
                NewtonBreadthYField.SetValue(section, by);
                HasNewtonField.SetValue(section, true);
            }
            if (enableBase)
            {
                section.AddSubsonicBaseDrag(-0.45f, 0.82f);
                section.AddBaseArea(1.85f, 0.82f);
            }

            section.SetCrossflowEta(0.68f);

            var list = (List<FARAeroSection.PartData>)PartDataField.GetValue(section);
            for (int i = 0; i < modules.Length; i++)
            {
                Vector3 xRef = RandomUnit(rng);
                Vector3 nRef = Vector3.ProjectOnPlane(RandomUnit(rng), xRef).normalized;
                Vector3 sx = Vector3.ProjectOnPlane(RandomUnit(rng), xRef).normalized;
                Vector3 sy = Vector3.Cross(xRef, sx).normalized;
                Vector3 axis = (xRef + 0.08f * nRef).normalized;
                Vector3 slenderAxis = (xRef + 0.04f * sx).normalized;

                list.Add(new FARAeroSection.PartData
                {
                    aeroModule = modules[i],
                    centroidPartSpace = new Vector3((float)(rng.NextDouble() * 2 - 1), (float)(rng.NextDouble() * 2 - 1), (float)(rng.NextDouble() * 2 - 1)),
                    xRefVectorPartSpace = xRef,
                    nRefVectorPartSpace = nRef,
                    axisPartSpace = axis,
                    slenderAxisPartSpace = slenderAxis,
                    dragFactor = 1f / modules.Length,
                    sxPartSpace = sx,
                    syPartSpace = sy
                });
            }

            return section;
        }

        private static Vector3 RandomUnit(System.Random rng)
        {
            var v = new Vector3(
                (float)(rng.NextDouble() * 2 - 1),
                (float)(rng.NextDouble() * 2 - 1),
                (float)(rng.NextDouble() * 2 - 1));
            return v.sqrMagnitude < 1e-4f ? Vector3.up : v.normalized;
        }

        [SkippableFact]
        public unsafe void EvaluateFlightBatchMatchesManagedAeroSectionAcrossAllModes()
        {
            UnityRuntime.Require();
            Assert.NotNull(CalculateAeroForcesMethod);

            var rng = new System.Random(202612);
            const int partCount = 6;
            var modules = new FARAeroPartModule[partCount];
            var kinematics = new AeroPartKinematics[partCount];
            var ctx = new RecordingFlightContext();

            for (int p = 0; p < partCount; p++)
            {
                var m = (FARAeroPartModule)FormatterServices.GetUninitializedObject(typeof(FARAeroPartModule));
                modules[p] = m;

                Vector3 vel = p == 5
                                  ? Vector3.zero // exercise zero-velocity skip
                                  : new Vector3((float)(rng.NextDouble() * 400 - 200),
                                                (float)(rng.NextDouble() * 600 - 150),
                                                (float)(rng.NextDouble() * 400 - 200));
                Vector3 ang = new Vector3((float)(rng.NextDouble() - 0.5),
                                          (float)(rng.NextDouble() - 0.5),
                                          (float)(rng.NextDouble() - 0.5));
                Vector3 com = new Vector3((float)(rng.NextDouble() * 0.4 - 0.2),
                                          (float)(rng.NextDouble() * 0.4 - 0.2),
                                          (float)(rng.NextDouble() * 0.4 - 0.2));
                m.partLocalVel = vel;
                m.partLocalAngVel = ang;
                ctx.Velocities[m] = vel;
                ctx.CoMOffsets[m] = com;

                kinematics[p] = new AeroPartKinematics
                {
                    LocalVel = new float3(vel.x, vel.y, vel.z),
                    LocalAngVel = new float3(ang.x, ang.y, ang.z),
                    CoMOffset = new float3(com.x, com.y, com.z),
                    Valid = 1,
                    HasForceModifier = 0
                };
            }

            var sections = new[]
            {
                BuildSyntheticSection(rng, modules, false, false, false, false),
                BuildSyntheticSection(rng, modules, true, false, false, true),
                BuildSyntheticSection(rng, modules, true, true, true, true),
                BuildSyntheticSection(rng, modules, false, false, true, false)
            };

            var batch = new VesselAeroBatch();
            batch.BakeForFlight(sections);

            bool savedSlender = FARDebugValues.slenderBodyLift;
            bool savedSupBody = FARDebugValues.supersonicBodyLift;
            bool savedNewton = FARDebugValues.newtonianBodyCrossflow;
            bool savedFaceNormal = FARDebugValues.crossflowFaceNormal;
            bool savedSubBase = FARDebugValues.subsonicBaseDrag;
            bool savedSupBase = FARDebugValues.supersonicBases;
            bool savedFinite = FARDebugValues.crossflowFiniteLength;

            try
            {
                (float mach, float rePerLen, float knudsen, float cf, bool faceNormal, bool finiteLen)[] cases =
                {
                    (0.20f, 1.5e5f, 0.0f, 0.0048f, false, false), // exercises flat [0, 0.3] crossFlowMach fast path
                    (0.35f, 2.5e5f, 0.0f, 0.0045f, false, false),
                    (0.92f, 4.0e6f, 0.001f, 0.0032f, true, true),
                    (2.40f, 1.5e7f, 0.005f, 0.0024f, true, true),
                    (8.50f, 1.2e6f, 0.08f, 0.0019f, false, true)
                };

                FARDebugValues.slenderBodyLift = true;
                FARDebugValues.supersonicBodyLift = true;
                FARDebugValues.newtonianBodyCrossflow = true;
                FARDebugValues.subsonicBaseDrag = true;
                FARDebugValues.supersonicBases = true;

                BurstCurveSegment[] cfMach = FARAeroSection.CrossFlowMachBurstSegments;
                BurstCurveSegment[] cfRe = FARAeroSection.CrossFlowReynoldsBurstSegments;
                var headers = new AeroSectionHeader[sections.Length];
                var accum = new AeroPartForceAccum[partCount];

                foreach (var c in cases)
                {
                    FARDebugValues.crossflowFaceNormal = c.faceNormal;
                    FARDebugValues.crossflowFiniteLength = c.finiteLen;
                    ctx.Forces.Clear();
                    ctx.Torques.Clear();

                    for (int s = 0; s < sections.Length; s++)
                    {
                        CalculateAeroForcesMethod.Invoke(sections[s], new object[] { c.mach, c.rePerLen, c.knudsen, c.cf, ctx, false });
                        sections[s].FillBatchHeader(c.mach, c.cf, out headers[s]);
                    }

                    fixed (AeroSectionHeader* hdrPtr = headers)
                    fixed (AeroPartSectionEntry* entPtr = batch.Entries)
                    fixed (AeroPartKinematics* partPtr = kinematics)
                    fixed (AeroPartForceAccum* accPtr = accum)
                    fixed (BurstCurveSegment* cfMachPtr = cfMach)
                    fixed (BurstCurveSegment* cfRePtr = cfRe)
                    {
                        AeroSectionBurstKernels.EvaluateFlightBatch(
                            hdrPtr, entPtr, batch.EntryCount, partPtr, accPtr, partCount,
                            c.mach, c.rePerLen, c.knudsen,
                            cfMachPtr, cfMach.Length, cfRePtr, cfRe.Length);
                    }

                    for (int p = 0; p < partCount; p++)
                    {
                        Vector3 expF = ctx.Forces.TryGetValue(modules[p], out Vector3 f) ? f : Vector3.zero;
                        Vector3 expT = ctx.Torques.TryGetValue(modules[p], out Vector3 t) ? t : Vector3.zero;
                        Vector3 actF = new Vector3(accum[p].LocalForce.x, accum[p].LocalForce.y, accum[p].LocalForce.z);
                        Vector3 actT = new Vector3(accum[p].LocalTorque.x, accum[p].LocalTorque.y, accum[p].LocalTorque.z);

                        AssertVectorClose(expF, actF, 1e-4f, $"Flight Force p={p} M={c.mach}");
                        AssertVectorClose(expT, actT, 1e-4f, $"Flight Torque p={p} M={c.mach}");
                    }
                }
            }
            finally
            {
                FARDebugValues.slenderBodyLift = savedSlender;
                FARDebugValues.supersonicBodyLift = savedSupBody;
                FARDebugValues.newtonianBodyCrossflow = savedNewton;
                FARDebugValues.crossflowFaceNormal = savedFaceNormal;
                FARDebugValues.subsonicBaseDrag = savedSubBase;
                FARDebugValues.supersonicBases = savedSupBase;
                FARDebugValues.crossflowFiniteLength = savedFinite;
            }
        }

        [SkippableFact]
        public unsafe void EvaluatePredictionBatchMatchesManagedSimulatedForceContext()
        {
            UnityRuntime.Require();
            Assert.NotNull(CalculateAeroForcesMethod);

            var rng = new System.Random(90013);
            const int partCount = 5;
            var modules = new FARAeroPartModule[partCount];
            var partStates = new AeroPredictionPartState[partCount];

            // Build synthetic stock-like DragCurvePseudoReynolds
            var exactPseudo = new ExactCurve(new[]
            {
                new Keyframe(0f, 3.0f, 0f, -15f),
                new Keyframe(0.1f, 1.5f, -5f, -2f),
                new Keyframe(1.0f, 1.0f, 0f, 0f),
                new Keyframe(1000f, 1.0f, 0f, 0f)
            });

            var ctx = new RecordingPredictionContext
            {
                WorldVel = new Vector3(120f, 480f, -65f),
                AtmDensity = 0.42f,
                DragPseudoCurve = exactPseudo
            };

            for (int p = 0; p < partCount; p++)
            {
                var m = (FARAeroPartModule)FormatterServices.GetUninitializedObject(typeof(FARAeroPartModule));
                modules[p] = m;

                Vector3 ang = new Vector3((float)(rng.NextDouble() * 0.4 - 0.2),
                                          (float)(rng.NextDouble() * 0.4 - 0.2),
                                          (float)(rng.NextDouble() * 0.4 - 0.2));
                m.partLocalAngVel = ang;

                quaternion rot = quaternion.EulerXYZ(
                    (float)(rng.NextDouble() * 2 - 1),
                    (float)(rng.NextDouble() * 2 - 1),
                    (float)(rng.NextDouble() * 2 - 1));
                float3 pos = new float3((float)(rng.NextDouble() * 10 - 5),
                                        (float)(rng.NextDouble() * 10 - 5),
                                        (float)(rng.NextDouble() * 10 - 5));
                float3 scale = new float3(1f, 1f, 1f);
                float4x4 l2w = float4x4.TRS(pos, rot, scale);
                float4x4 w2l = math.inverse(l2w);
                float3 com = new float3((float)(rng.NextDouble() * 0.3 - 0.15),
                                        (float)(rng.NextDouble() * 0.3 - 0.15),
                                        (float)(rng.NextDouble() * 0.3 - 0.15));

                var state = new AeroPredictionPartState
                {
                    WorldToLocal = w2l,
                    LocalToWorld = l2w,
                    Rotation = rot,
                    LocalAngVel = new float3(ang.x, ang.y, ang.z),
                    CoMOffset = com,
                    Valid = p == 4 ? (byte)0 : (byte)1 // verify invalid part skip
                };
                partStates[p] = state;
                ctx.PartStates[m] = state;
            }

            var sections = new[]
            {
                BuildSyntheticSection(rng, modules, true, true, true, true),
                BuildSyntheticSection(rng, modules, false, false, false, true)
            };

            var batch = new VesselAeroBatch();
            batch.BakeForFlight(sections);

            float mach = 1.85f;
            float rePerLen = 8e6f;
            float knudsen = 0.002f;
            float cf = 0.0029f;

            var headers = new AeroSectionHeader[sections.Length];
            for (int s = 0; s < sections.Length; s++)
            {
                CalculateAeroForcesMethod.Invoke(sections[s], new object[] { mach, rePerLen, knudsen, cf, ctx, false });
                sections[s].FillBatchHeader(mach, cf, out headers[s]);
            }

            BurstCurveSegment[] cfMach = FARAeroSection.CrossFlowMachBurstSegments;
            BurstCurveSegment[] cfRe = FARAeroSection.CrossFlowReynoldsBurstSegments;
            BurstCurveSegment[] dragRe = exactPseudo.BurstSegments;

            AeroPredictionResult actual;
            fixed (AeroSectionHeader* hdrPtr = headers)
            fixed (AeroPartSectionEntry* entPtr = batch.Entries)
            fixed (AeroPredictionPartState* partPtr = partStates)
            fixed (BurstCurveSegment* cfMachPtr = cfMach)
            fixed (BurstCurveSegment* cfRePtr = cfRe)
            fixed (BurstCurveSegment* dragRePtr = dragRe)
            {
                AeroSectionBurstKernels.EvaluatePredictionBatch(
                    hdrPtr, entPtr, batch.EntryCount, partPtr,
                    new float3(ctx.WorldVel.x, ctx.WorldVel.y, ctx.WorldVel.z),
                    ctx.AtmDensity, mach, rePerLen, knudsen,
                    cfMachPtr, cfMach.Length, cfRePtr, cfRe.Length,
                    dragRePtr, dragRe.Length, out actual);
            }

            AssertVector3dClose(ctx.Center.force, new Vector3d(actual.Force.x, actual.Force.y, actual.Force.z), 1e-4, "Prediction Force");
            AssertVector3dClose(ctx.Center.torque, new Vector3d(actual.Torque.x, actual.Torque.y, actual.Torque.z), 1e-4, "Prediction Torque");
            AssertVector3dClose(ctx.Center.pos, new Vector3d(actual.Pos.x, actual.Pos.y, actual.Pos.z), 1e-4, "Prediction Pos");
            double amtTol = 1e-4 * Math.Max(1.0, Math.Abs(ctx.Center.amount));
            Assert.True(Math.Abs(ctx.Center.amount - actual.Amount) <= amtTol,
                        $"Prediction Amount mismatch: expected={ctx.Center.amount}, actual={actual.Amount}");
        }

        [SkippableFact]
        public void ShouldFailAeroStressMatchesProjectOnPlaneFormula()
        {
            UnityRuntime.Require();
            var rng = new System.Random(5150);
            double[] submergedCases = { 0.0, 0.01, 0.5, 1.0 };
            for (int i = 0; i < 400; i++)
            {
                var f = new Vector3(
                    (float)(rng.NextDouble() * 400 - 200),
                    (float)(rng.NextDouble() * 400 - 200),
                    (float)(rng.NextDouble() * 400 - 200));
                double maxY = i % 10 == 0 ? double.MaxValue : rng.NextDouble() * 300;
                double maxXZ = i % 11 == 0 ? double.MaxValue : rng.NextDouble() * 300;
                double sub = submergedCases[i % submergedCases.Length];

                bool expected = maxY * (1.0 + sub * 1000.0) < f.y ||
                                Vector3.ProjectOnPlane(f, Vector3.up).magnitude > maxXZ * (1.0 + sub * 1000.0);
                bool actual = FARAeroPartModule.ShouldFailAeroStress(f, maxY, maxXZ, sub);
                Assert.Equal(expected, actual);
            }

            // Verify max-value early-out and NaN safety
            Assert.False(FARAeroPartModule.ShouldFailAeroStress(new Vector3(1e10f, 1e10f, 1e10f), double.MaxValue, double.MaxValue, 0.0));
            Assert.False(FARAeroPartModule.ShouldFailAeroStress(new Vector3(float.NaN, float.NaN, float.NaN), 10.0, 10.0, 0.0));
        }

        private static void AssertVectorClose(Vector3 expected, Vector3 actual, float relTol, string label)
        {
            float scale = Math.Max(1f, expected.magnitude);
            float err = (expected - actual).magnitude;
            Assert.True(err <= relTol * scale, $"{label}: expected={expected}, actual={actual}, err={err}");
        }

        private static void AssertVector3dClose(Vector3d expected, Vector3d actual, double relTol, string label)
        {
            double scale = Math.Max(1.0, expected.magnitude);
            double err = (expected - actual).magnitude;
            Assert.True(err <= relTol * scale, $"{label}: expected={expected}, actual={actual}, err={err}");
        }
    }
}
