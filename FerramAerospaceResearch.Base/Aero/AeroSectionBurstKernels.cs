using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using AOT;
using Unity.Burst;
using Unity.Mathematics;

namespace FerramAerospaceResearch.Aero
{
    /// <summary>
    /// Burst-compiled unmanaged body-section aerodynamics batch kernels for flight and predictions.
    /// Evaluates every <see cref="AeroPartSectionEntry"/> across all vessel sections in a single
    /// LLVM-12 compiled pass, with an identical transparent C# fallback when Burst is unavailable
    /// (such as offline .NET Framework unit tests).
    /// </summary>
    [BurstCompile]
    public static unsafe class AeroSectionBurstKernels
    {
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate void EvaluateFlightBatchDelegate(
            AeroSectionHeader* headers,
            AeroPartSectionEntry* entries,
            int entryCount,
            AeroPartKinematics* parts,
            AeroPartForceAccum* outAccum,
            int partCount,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            BurstCurveSegment* cfMachSegs,
            int cfMachCount,
            BurstCurveSegment* cfReSegs,
            int cfReCount);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate void EvaluatePredictionBatchDelegate(
            AeroSectionHeader* headers,
            AeroPartSectionEntry* entries,
            int entryCount,
            AeroPredictionPartState* parts,
            float3* worldVel,
            float atmDensity,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            BurstCurveSegment* cfMachSegs,
            int cfMachCount,
            BurstCurveSegment* cfReSegs,
            int cfReCount,
            BurstCurveSegment* dragPseudoReSegs,
            int dragPseudoReCount,
            AeroPredictionResult* outResult);

        private static bool initialized;
        private static readonly object initLock = new object();
        private static FunctionPointer<EvaluateFlightBatchDelegate> flightBatchFn;
        private static FunctionPointer<EvaluatePredictionBatchDelegate> predictionBatchFn;
        private static bool burstActive;

        public static bool IsBurstActive
        {
            get
            {
                EnsureInitialized();
                return burstActive;
            }
        }

        private static void EnsureInitialized()
        {
            if (initialized)
                return;
            lock (initLock)
            {
                if (initialized)
                    return;
                try
                {
                    if (BurstCompiler.IsEnabled)
                    {
                        flightBatchFn = BurstCompiler.CompileFunctionPointer<EvaluateFlightBatchDelegate>(EvaluateFlightBatchImpl);
                        predictionBatchFn = BurstCompiler.CompileFunctionPointer<EvaluatePredictionBatchDelegate>(EvaluatePredictionBatchImpl);
                        burstActive = flightBatchFn.IsCreated && predictionBatchFn.IsCreated;
                    }
                }
                catch
                {
                    burstActive = false;
                }

                initialized = true;
            }
        }

        public static void EvaluateFlightBatch(
            AeroSectionHeader* headers,
            AeroPartSectionEntry* entries,
            int entryCount,
            AeroPartKinematics* parts,
            AeroPartForceAccum* outAccum,
            int partCount,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            BurstCurveSegment* cfMachSegs,
            int cfMachCount,
            BurstCurveSegment* cfReSegs,
            int cfReCount)
        {
            EnsureInitialized();
            if (burstActive)
            {
                flightBatchFn.Invoke(
                    headers, entries, entryCount, parts, outAccum, partCount,
                    machNumber, reynoldsPerUnitLength, pseudoKnudsenNumber,
                    cfMachSegs, cfMachCount, cfReSegs, cfReCount);
            }
            else
            {
                EvaluateFlightBatchImpl(
                    headers, entries, entryCount, parts, outAccum, partCount,
                    machNumber, reynoldsPerUnitLength, pseudoKnudsenNumber,
                    cfMachSegs, cfMachCount, cfReSegs, cfReCount);
            }
        }

        public static void EvaluatePredictionBatch(
            AeroSectionHeader* headers,
            AeroPartSectionEntry* entries,
            int entryCount,
            AeroPredictionPartState* parts,
            float3 worldVel,
            float atmDensity,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            BurstCurveSegment* cfMachSegs,
            int cfMachCount,
            BurstCurveSegment* cfReSegs,
            int cfReCount,
            BurstCurveSegment* dragPseudoReSegs,
            int dragPseudoReCount,
            out AeroPredictionResult result)
        {
            EnsureInitialized();
            AeroPredictionResult res = default;
            if (burstActive)
            {
                predictionBatchFn.Invoke(
                    headers, entries, entryCount, parts, &worldVel, atmDensity,
                    machNumber, reynoldsPerUnitLength, pseudoKnudsenNumber,
                    cfMachSegs, cfMachCount, cfReSegs, cfReCount,
                    dragPseudoReSegs, dragPseudoReCount, &res);
            }
            else
            {
                EvaluatePredictionBatchImpl(
                    headers, entries, entryCount, parts, &worldVel, atmDensity,
                    machNumber, reynoldsPerUnitLength, pseudoKnudsenNumber,
                    cfMachSegs, cfMachCount, cfReSegs, cfReCount,
                    dragPseudoReSegs, dragPseudoReCount, &res);
            }

            result = res;
        }

        /// <summary>
        /// Exact single-precision Hermite evaluation matching <c>ExactCurve.Evaluate</c> for Clamp wrap modes.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float EvaluateCurve(BurstCurveSegment* segs, int count, float t)
        {
            if (math.isnan(t))
                return t;
            if (count <= 0)
                return 0f;
            if (count == 1)
                return segs[0].Value;

            if (t >= segs[count - 1].Time)
                return segs[count - 1].Value;
            if (t < segs[0].Time)
                return segs[0].Value;

            int lo = 0;
            int len = count;
            while (len > 0)
            {
                int half = len >> 1;
                int middle = lo + half;
                if (t < segs[middle].Time)
                {
                    len = half;
                }
                else
                {
                    lo = middle + 1;
                    len = len - half - 1;
                }
            }

            int lhs = lo - 1;
            if (lhs < 0)
                return segs[0].Value;
            if (lhs >= count - 1)
                return segs[count - 1].Value;

            BurstCurveSegment seg = segs[lhs];
            float u = t - seg.Time;
            return (float)((float)(u * (float)((float)(u * (float)((float)(u * seg.C0) + seg.C1)) + seg.C2)) + seg.Value);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double SignDouble(double x)
        {
            return x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static float3 ProjectOnPlaneNormalized(float3 vector, float3 planeNormal)
        {
            float sqrMag = math.dot(planeNormal, planeNormal);
            float3 proj = sqrMag < 1.17549435E-38f
                              ? vector
                              : vector - planeNormal * (math.dot(vector, planeNormal) / sqrMag);
            float mag = math.length(proj);
            return mag > 1E-05f ? proj / mag : float3.zero;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static float CalculateCrossFlowDrag(
            float crossFlowMach,
            float crossFlowReynolds,
            BurstCurveSegment* cfMachSegs,
            int cfMachCount,
            BurstCurveSegment* cfReSegs,
            int cfReCount)
        {
            if (crossFlowMach > 0.5f)
                return EvaluateCurve(cfMachSegs, cfMachCount, crossFlowMach);

            // Fast path on the flat [0, 0.3] segment of FAR's crossFlowDragMachCurve (constant 1.2f, reynoldsInfluenceFactor == 1f)
            if (crossFlowMach >= 0f && crossFlowMach <= 0.3f &&
                cfMachCount >= 2 &&
                cfMachSegs[0].Time == 0f && cfMachSegs[0].Value == 1.2f &&
                cfMachSegs[0].C0 == 0f && cfMachSegs[0].C1 == 0f && cfMachSegs[0].C2 == 0f &&
                cfMachSegs[1].Time == 0.3f)
            {
                float reDrag = EvaluateCurve(cfReSegs, cfReCount, crossFlowReynolds);
                return ((reDrag - 1f) + 1f) * 1.2f;
            }

            float reynoldsInfluenceFactor = 1f;
            if (crossFlowMach > 0.4f)
                reynoldsInfluenceFactor -= (crossFlowMach - 0.4f) * 10f;

            float crossFlowDrag = EvaluateCurve(cfReSegs, cfReCount, crossFlowReynolds);
            crossFlowDrag = (crossFlowDrag - 1f) * reynoldsInfluenceFactor + 1f;
            crossFlowDrag *= EvaluateCurve(cfMachSegs, cfMachCount, crossFlowMach);
            return crossFlowDrag;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double CdMaxFlatPlateFromMach(double M)
        {
            if (M < 0.5)
                return 2.0;
            if (M > 1.2)
                return 0.4 / (M * M - 1.0) + 1.75;
            if (M >= 1.0)
                return 3.39 - 0.609091 * M;
            double result = M - 0.5;
            result *= result;
            return result * 2.0 + 2.0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double CrossflowFiniteLength(double crossflowMach, float crossflowEta, byte flags)
        {
            if ((flags & AeroSectionFlags.CrossflowFiniteLengthOn) == 0)
                return 1.0;
            double supersonic = math.clamp((crossflowMach - 0.8) / 0.4, 0.0, 1.0);
            supersonic *= supersonic * (3.0 - 2.0 * supersonic);
            return crossflowEta + (1.0 - crossflowEta) * supersonic;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void CrossflowOnFaceSplit(
            double newtonWidth,
            double breadth,
            double cylinder,
            double plate,
            out double round,
            out double flat,
            double roundArea)
        {
            if (breadth <= 0.0)
            {
                round = 0.0;
                flat = 0.0;
                return;
            }

            double f = 3.0 * newtonWidth / breadth - 2.0;
            if (f < 0.0)
                f = 0.0;
            else if (f > 1.0)
                f = 1.0;

            round = (roundArea < 0.0 ? breadth : roundArea) * cylinder * (1.0 - f);
            flat = breadth * plate * f;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void ComputeEntryForceAndTorque(
            in AeroSectionHeader h,
            in AeroPartSectionEntry e,
            float3 velLocal,
            float3 angVelLocal,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            BurstCurveSegment* cfMachSegs,
            int cfMachCount,
            BurstCurveSegment* cfReSegs,
            int cfReCount,
            out float outVelLocalSqrMag,
            out float outVelLocalMag,
            out float3 outVelLocalNorm,
            out float3 outForceVector,
            out float3 outTorqueVector)
        {
            float3 xRefVector = e.XRefVectorPartSpace;
            float3 nRefVector = e.NRefVectorPartSpace;

            velLocal += math.cross(e.CentroidPartSpace, angVelLocal);
            float velLocalSqrMag = math.lengthsq(velLocal);
            float velLocalMag = velLocalSqrMag > 1e-10f ? math.sqrt(velLocalSqrMag) : 0f;
            float3 velLocalNorm = velLocalMag > 0f ? velLocal * (1f / velLocalMag) : float3.zero;
            float3 localNormalForceVec = ProjectOnPlaneNormalized(-velLocalNorm, xRefVector);

            double cosAoA = math.dot(xRefVector, velLocalNorm);
            double cosSqrAoA = cosAoA * cosAoA;
            double sinSqrAoA = math.max(1.0 - cosSqrAoA, 0.0);
            double sinAoA = math.sqrt(sinSqrAoA);
            double sin2AoA = 2.0 * sinAoA * math.abs(cosAoA);
            double cosHalfAoA = math.sqrt(0.5 + 0.5 * math.abs(cosAoA));

            float3 slenderForce = float3.zero;
            double baseForce = 0.0;

            double nForce = h.PotentialFlowNormalForce * SignDouble(cosAoA) * cosHalfAoA * sin2AoA;
            if (nForce < 0.0)
                nForce = 0.0;

            if ((h.Flags & AeroSectionFlags.SlenderOn) != 0)
            {
                float3 axis = e.SlenderAxisPartSpace;
                double cosBody = math.dot(axis, velLocalNorm);
                double sinBody = math.min((double)math.length(math.cross(axis, velLocalNorm)), 1.0);
                double slenderArea = h.SlenderBodyNormalForce;
                if ((h.Flags & AeroSectionFlags.SupBodyOn) != 0)
                {
                    double past = math.clamp((machNumber * sinBody - 0.5) / 0.5, 0.0, 1.0);
                    past *= past * (3.0 - 2.0 * past);
                    slenderArea += (1.0 - past) * h.SupBodyDelta;
                }

                double slender = slenderArea * SignDouble(cosBody) * math.sqrt(0.5 + 0.5 * math.abs(cosBody)) *
                                 2.0 * sinBody * math.abs(cosBody);
                double hypersonic = math.clamp(machNumber * sinBody - 1.0, 0.0, 1.0);
                hypersonic *= hypersonic * (3.0 - 2.0 * hypersonic);
                float3 slenderDir = ProjectOnPlaneNormalized(-velLocalNorm, axis);
                float slenderFactor = math.dot(slenderDir, nRefVector);
                slenderFactor *= slenderFactor;
                slenderFactor = h.InvFlatnessRatio * (1f - slenderFactor) + h.FlatnessRatio * slenderFactor;
                slenderForce = (float)((1.0 - hypersonic) * slender * slenderFactor) * slenderDir;
                nForce *= hypersonic;
            }

            float normalForceFactor = math.abs(math.dot(localNormalForceVec, nRefVector));
            normalForceFactor *= normalForceFactor;
            normalForceFactor = h.InvFlatnessRatio * (1f - normalForceFactor) + h.FlatnessRatio * normalForceFactor;

            float crossFlowMach = machNumber * (float)sinAoA;
            float3 faceForce = float3.zero;
            float crossFlowReynolds = reynoldsPerUnitLength * h.Diameter * (float)sinAoA / normalForceFactor;

            if ((h.Flags & AeroSectionFlags.NewtonOn) != 0)
            {
                float cx = math.dot(localNormalForceVec, e.SxPartSpace);
                float cy = math.dot(localNormalForceVec, e.SyPartSpace);
                float nx = math.dot(e.SxPartSpace, nRefVector);
                float ny = math.dot(e.SyPartSpace, nRefVector);
                double roundAreaX = h.ViscCrossflowDrag * (h.InvFlatnessRatio * (1f - nx * nx) + h.FlatnessRatio * nx * nx);
                double roundAreaY = h.ViscCrossflowDrag * (h.InvFlatnessRatio * (1f - ny * ny) + h.FlatnessRatio * ny * ny);
                double cyl = CalculateCrossFlowDrag(crossFlowMach, crossFlowReynolds, cfMachSegs, cfMachCount, cfReSegs, cfReCount);
                double plate = CdMaxFlatPlateFromMach(crossFlowMach);
                double eta = CrossflowFiniteLength(crossFlowMach, h.CrossflowEta, h.Flags);
                nForce *= normalForceFactor;

                CrossflowOnFaceSplit(cx > 0f ? h.NewtonXLo : h.NewtonXHi, h.NewtonBreadthY, cyl, plate,
                                     out double roundX, out double flatX, roundAreaX);
                CrossflowOnFaceSplit(cy > 0f ? h.NewtonYLo : h.NewtonYHi, h.NewtonBreadthX, cyl, plate,
                                     out double roundY, out double flatY, roundAreaY);

                if ((h.Flags & AeroSectionFlags.FaceNormalOn) != 0)
                {
                    double normal = math.clamp((crossFlowMach - 0.8) / 0.4, 0.0, 1.0);
                    normal *= normal * (3.0 - 2.0 * normal);
                    nForce += (cx * cx * (roundX + (1.0 - normal) * flatX) + cy * cy * (roundY + (1.0 - normal) * flatY)) *
                              sinSqrAoA * eta;
                    faceForce = (float)(normal * cx * math.abs(cx) * flatX * sinSqrAoA * eta) * e.SxPartSpace +
                                (float)(normal * cy * math.abs(cy) * flatY * sinSqrAoA * eta) * e.SyPartSpace;
                }
                else
                {
                    double faceX = roundX + flatX;
                    double faceY = roundY + flatY;
                    nForce += (cx * cx * faceX + cy * cy * faceY) * sinSqrAoA * eta;
                }
            }
            else
            {
                nForce += h.ViscCrossflowDrag * sinSqrAoA *
                          CalculateCrossFlowDrag(crossFlowMach, crossFlowReynolds, cfMachSegs, cfMachCount, cfReSegs, cfReCount) *
                          CrossflowFiniteLength(crossFlowMach, h.CrossflowEta, h.Flags);
                nForce *= normalForceFactor;
            }

            double xForce = -h.SkinFrictionForce * SignDouble(cosAoA) * cosSqrAoA;
            double localVelForce = xForce * pseudoKnudsenNumber;
            xForce -= localVelForce;
            localVelForce = math.abs(localVelForce);

            float moment = (float)(cosAoA * sinAoA);
            float dampingMoment = 4f * moment;

            if (cosAoA > 0.0)
            {
                xForce += cosSqrAoA * h.XForceAoA0;
                if (h.BaseDragTotal != 0.0)
                {
                    double cosBase = math.dot(e.AxisPartSpace, velLocalNorm);
                    if (cosBase > 0.0)
                        baseForce += cosBase * cosBase * h.BaseDragTotal;
                }

                moment *= h.MomentFactorFwd;
                dampingMoment *= h.MomentFactorFwd;
            }
            else
            {
                xForce += cosSqrAoA * h.XForceAoA180;
                moment *= h.MomentFactorBack;
                dampingMoment *= h.MomentFactorBack;
            }

            moment /= normalForceFactor;
            dampingMoment = math.abs(dampingMoment) * 0.1f;

            float3 forceVector = (float)xForce * xRefVector + (float)nForce * localNormalForceVec + faceForce +
                                 slenderForce + (float)baseForce * e.AxisPartSpace;
            forceVector -= (float)localVelForce * velLocalNorm;

            float3 torqueVector = math.cross(xRefVector, localNormalForceVec) * moment;

            float3 axialAngLocalVel = math.dot(xRefVector, angVelLocal) * xRefVector;
            float3 nonAxialAngLocalVel = angVelLocal - axialAngLocalVel;

            float velDenom = velLocalSqrMag > 0.001f ? velLocalSqrMag : 0.001f;
            torqueVector -= dampingMoment * nonAxialAngLocalVel +
                            axialAngLocalVel *
                            (h.RollDampingMoment * math.length(axialAngLocalVel)) /
                            velDenom;

            outVelLocalSqrMag = velLocalSqrMag;
            outVelLocalMag = velLocalMag;
            outVelLocalNorm = velLocalNorm;
            outForceVector = forceVector * e.DragFactor;
            outTorqueVector = torqueVector * e.DragFactor;
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(EvaluateFlightBatchDelegate))]
        private static void EvaluateFlightBatchImpl(
            AeroSectionHeader* headers,
            AeroPartSectionEntry* entries,
            int entryCount,
            AeroPartKinematics* parts,
            AeroPartForceAccum* outAccum,
            int partCount,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            BurstCurveSegment* cfMachSegs,
            int cfMachCount,
            BurstCurveSegment* cfReSegs,
            int cfReCount)
        {
            for (int p = 0; p < partCount; p++)
            {
                outAccum[p].LocalForce = float3.zero;
                outAccum[p].LocalTorque = float3.zero;
            }

            for (int i = 0; i < entryCount; i++)
            {
                AeroPartSectionEntry e = entries[i];
                AeroPartKinematics part = parts[e.PartIndex];
                if (part.Valid == 0 || part.HasForceModifier != 0)
                    continue;

                float3 velLocal = part.LocalVel;
                if (math.lengthsq(velLocal) == 0f)
                    continue;

                ComputeEntryForceAndTorque(
                    in headers[e.SectionIndex],
                    in e,
                    velLocal,
                    part.LocalAngVel,
                    machNumber,
                    reynoldsPerUnitLength,
                    pseudoKnudsenNumber,
                    cfMachSegs,
                    cfMachCount,
                    cfReSegs,
                    cfReCount,
                    out _,
                    out _,
                    out _,
                    out float3 forceVector,
                    out float3 torqueVector);

                float3 localRad = e.CentroidPartSpace - part.CoMOffset;
                outAccum[e.PartIndex].LocalForce += forceVector;
                outAccum[e.PartIndex].LocalTorque += math.cross(localRad, forceVector) + torqueVector;
            }
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(EvaluatePredictionBatchDelegate))]
        private static void EvaluatePredictionBatchImpl(
            AeroSectionHeader* headers,
            AeroPartSectionEntry* entries,
            int entryCount,
            AeroPredictionPartState* parts,
            float3* worldVelPtr,
            float atmDensity,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            BurstCurveSegment* cfMachSegs,
            int cfMachCount,
            BurstCurveSegment* cfReSegs,
            int cfReCount,
            BurstCurveSegment* dragPseudoReSegs,
            int dragPseudoReCount,
            AeroPredictionResult* outResult)
        {
            float3 worldVel = *worldVelPtr;
            double3 totalForce = double3.zero;
            double3 totalTorque = double3.zero;
            double3 totalPos = double3.zero;
            double totalAmount = 0.0;

            for (int i = 0; i < entryCount; i++)
            {
                AeroPartSectionEntry e = entries[i];
                AeroPredictionPartState part = parts[e.PartIndex];
                if (part.Valid == 0)
                    continue;

                // WorldToLocal.MultiplyVector(worldVel): rotation + scale, no translation
                float3 velLocal = part.WorldToLocal.c0.xyz * worldVel.x +
                                  part.WorldToLocal.c1.xyz * worldVel.y +
                                  part.WorldToLocal.c2.xyz * worldVel.z;
                if (math.lengthsq(velLocal) == 0f)
                    continue;

                ComputeEntryForceAndTorque(
                    in headers[e.SectionIndex],
                    in e,
                    velLocal,
                    part.LocalAngVel,
                    machNumber,
                    reynoldsPerUnitLength,
                    pseudoKnudsenNumber,
                    cfMachSegs,
                    cfMachCount,
                    cfReSegs,
                    cfReCount,
                    out float appliedVelSqrMag,
                    out float velMag,
                    out float3 localVelNormApply,
                    out float3 forceVector,
                    out float3 torqueVector);

                double tmp = 0.0005 * appliedVelSqrMag;
                double dynamicPressurekPa = tmp * atmDensity;

                float pseudoReynolds = atmDensity * velMag;
                float dragPseudo = EvaluateCurve(dragPseudoReSegs, dragPseudoReCount, pseudoReynolds);
                double dragFactor = dynamicPressurekPa * math.max(dragPseudo, 1.0f);
                double liftFactor = dynamicPressurekPa;

                float3 localForceTemp = math.dot(localVelNormApply, forceVector) * localVelNormApply;
                float3 partLocalForce = localForceTemp * (float)dragFactor +
                                        (forceVector - localForceTemp) * (float)liftFactor;

                // TransformDirection: pure rotation (matches Unity Transform.TransformDirection / FrozenPartTransform)
                float3 worldForce = math.mul(part.Rotation, partLocalForce);
                float3 worldTorque = math.mul(part.Rotation, torqueVector * (float)dynamicPressurekPa);
                if (math.isnan(worldForce.x) || math.isnan(worldTorque.x))
                    continue;

                // TransformPoint: LocalToWorld.MultiplyPoint3x4(centroidPartSpace - comOffset)
                float3 relCentroid = e.CentroidPartSpace - part.CoMOffset;
                float3 centroid = part.LocalToWorld.c0.xyz * relCentroid.x +
                                  part.LocalToWorld.c1.xyz * relCentroid.y +
                                  part.LocalToWorld.c2.xyz * relCentroid.z +
                                  part.LocalToWorld.c3.xyz;

                double3 wf = new double3(worldForce.x, worldForce.y, worldForce.z);
                double3 wt = new double3(worldTorque.x, worldTorque.y, worldTorque.z);
                double3 wc = new double3(centroid.x, centroid.y, centroid.z);
                double size = math.length(wf);

                totalForce += wf;
                totalTorque += math.cross(wc, wf) + wt;
                totalPos += wc * size;
                totalAmount += size;
            }

            outResult->Force = totalForce;
            outResult->Torque = totalTorque;
            outResult->Pos = totalPos;
            outResult->Amount = totalAmount;
        }
    }
}
