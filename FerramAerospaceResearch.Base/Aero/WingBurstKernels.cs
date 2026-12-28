using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using AOT;
using Unity.Burst;
using Unity.Mathematics;

namespace FerramAerospaceResearch.Aero
{
    /// <summary>
    /// Burst-compiled supersonic &amp; carryover math kernels for <c>FARWingAerodynamicModel</c>.
    /// Consolidates the ~35 transcendental operations and Prandtl-Meyer curve lookups of
    /// <c>GetSupersonicPressureDifference</c> and the 24-iteration <c>PlanarCarryover</c> integral
    /// into single native LLVM-12 calls, with an identical transparent C# fallback outside Unity.
    /// </summary>
    [BurstCompile]
    public static unsafe class WingBurstKernels
    {
        private const double PI = 3.14159265358979323846;
        private const double Rad2Deg = 180.0 / PI;
        private const double Deg2Rad = PI / 180.0;
        private const double HalfAngle = 0.05;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate double PlanarCarryoverDelegate(double p, double q);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate double SupersonicPressureDiffDelegate(
            double M,
            double AoA,
            double tanSweepLE,
            double gamma,
            byte modelFixes,
            byte newtonianDetachedWing,
            double maxPmTurnAngle,
            BurstCurveSegment* pmMachSegs,
            int pmMachCount,
            BurstCurveSegment* pmAngleSegs,
            int pmAngleCount);

        private static bool initialized;
        private static readonly object initLock = new object();
        private static FunctionPointer<PlanarCarryoverDelegate> planarCarryoverFn;
        private static FunctionPointer<SupersonicPressureDiffDelegate> supersonicPressureDiffFn;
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
                        planarCarryoverFn = BurstCompiler.CompileFunctionPointer<PlanarCarryoverDelegate>(PlanarCarryoverImpl);
                        supersonicPressureDiffFn = BurstCompiler.CompileFunctionPointer<SupersonicPressureDiffDelegate>(SupersonicPressureDiffImpl);
                        burstActive = planarCarryoverFn.IsCreated && supersonicPressureDiffFn.IsCreated;
                    }
                }
                catch
                {
                    burstActive = false;
                }

                initialized = true;
            }
        }

        public static double PlanarCarryover(double p, double q)
        {
            EnsureInitialized();
            if (burstActive)
                return planarCarryoverFn.Invoke(p, q);
            return PlanarCarryoverImpl(p, q);
        }

        public static double SupersonicPressureDiff(
            double M,
            double AoA,
            double tanSweepLE,
            double gamma,
            bool modelFixes,
            bool newtonianDetachedWing,
            double maxPmTurnAngle,
            BurstCurveSegment* pmMachSegs,
            int pmMachCount,
            BurstCurveSegment* pmAngleSegs,
            int pmAngleCount)
        {
            EnsureInitialized();
            byte mf = modelFixes ? (byte)1 : (byte)0;
            byte nd = newtonianDetachedWing ? (byte)1 : (byte)0;
            if (burstActive)
            {
                return supersonicPressureDiffFn.Invoke(
                    M, AoA, tanSweepLE, gamma, mf, nd, maxPmTurnAngle,
                    pmMachSegs, pmMachCount, pmAngleSegs, pmAngleCount);
            }

            return SupersonicPressureDiffImpl(
                M, AoA, tanSweepLE, gamma, mf, nd, maxPmTurnAngle,
                pmMachSegs, pmMachCount, pmAngleSegs, pmAngleCount);
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(PlanarCarryoverDelegate))]
        private static double PlanarCarryoverImpl(double p, double q)
        {
            if (!(p > 0.0))
                return 0.0;

            const int n = 24;
            double maxQ = 1.0 + (q > 0.0 ? q : 0.0);
            double invN = 1.0 / n;
            double invPi = 1.0 / PI;
            double sum = 0.0;

            for (int i = 0; i < n; i++)
            {
                double u = (i + 0.5) * invN * p;
                double hi = u + 1.0;
                if (maxQ < hi)
                    hi = maxQ;
                if (hi <= u)
                    continue;
                double ratio = u / hi;
                if (ratio > 1.0)
                    ratio = 1.0;
                double diffSq = hi * hi - u * u;
                if (diffSq < 0.0)
                    diffSq = 0.0;
                double top = hi * math.acos(ratio) - u * math.log(hi + math.sqrt(diffSq));
                sum += (top + u * math.log(u)) * invPi;
            }

            return sum * p * invN;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double StagnationPressureCalc(double M, double gamma)
        {
            double ratio = M * M;
            ratio *= gamma - 1.0;
            ratio *= 0.5;
            ratio += 1.0;
            return math.pow(ratio, gamma / (gamma - 1.0));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double RayleighPitotTubeStagPressure(double M, double gamma)
        {
            if (M <= 1.0)
                return StagnationPressureCalc(M, gamma);

            double value = (gamma + 1.0) * M;
            value *= value;
            value /= 4.0 * gamma * M * M - 2.0 * (gamma - 1.0);
            value = math.pow(value, gamma / (gamma - 1.0));
            value *= 1.0 - gamma + 2.0 * gamma * M * M;
            value /= gamma + 1.0;
            return value;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double PressureBehindShockCalc(double M, double gamma)
        {
            double ratio = M * M;
            ratio *= 2.0 * gamma;
            ratio -= gamma - 1.0;
            ratio /= gamma + 1.0;
            return ratio;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double MachBehindShockCalc(double M, double gamma)
        {
            double ratio = gamma - 1.0;
            ratio *= M * M;
            ratio += 2.0;
            ratio /= 2.0 * gamma * M * M - (gamma - 1.0);
            return math.sqrt(ratio);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double ObliqueShockDownstreamMach(double M, double sinBeta, double gamma)
        {
            double minSin = 1.0 / math.max(M, 1.0);
            double clampedSin = math.clamp(sinBeta, minSin, 1.0);
            double beta = math.asin(clampedSin);
            double m2 = M * M;
            double m2s2 = m2 * clampedSin * clampedSin;
            double normalOutM = MachBehindShockCalc(math.sqrt(math.max(m2s2, 1.0)), gamma);
            double theta = math.atan(2.0 / math.tan(beta) * math.max(m2s2 - 1.0, 0.0) /
                                     (m2 * (gamma + math.cos(2.0 * beta)) + 2.0));
            return normalOutM / math.max(math.sin(beta - theta), 1e-6);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double CalculateSinMaxShockAngle(double M, double gamma)
        {
            double M2 = M * M;
            double gamP1_2_M2 = (gamma + 1.0) * 0.5 * M2;

            double b = (2.0 - gamP1_2_M2) * M2;
            double a = gamma * M2 * M2;
            double c = -(gamP1_2_M2 + 1.0);

            double tmp = b * b - 4.0 * a * c;
            double sin2def = (-b + math.sqrt(math.max(tmp, 0.0))) / (2.0 * a);
            return math.sqrt(sin2def);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double CalculateSinWeakObliqueShockAngle(double M, double gamma, double deflectionAngle)
        {
            double M2 = M * M;
            double recipM2 = 1.0 / M2;
            double sin2def = math.sin(deflectionAngle);
            sin2def *= sin2def;

            double b = M2 + 2.0;
            b *= recipM2;
            b += gamma * sin2def;
            b = -b;

            double c = gamma + 1.0;
            c *= c * 0.25f;
            c += (gamma - 1.0) * recipM2;
            c *= sin2def;
            c += (2.0 * M2 + 1.0) * recipM2 * recipM2;

            double d = sin2def - 1.0;
            d *= recipM2 * recipM2;

            double Q = c * 0.33333333 - b * b * 0.111111111;
            double R = 0.16666667 * b * c - 0.5f * d - 0.037037037 * b * b * b;
            double D = Q * Q * Q + R * R;

            if (D > 0.001)
                return double.NaN;

            double phi = math.atan(math.sqrt(math.max(-D, 0.0)) / R);
            if (R < 0.0)
                phi += PI;
            phi *= 0.33333333;

            double chiW = -0.33333333 * b -
                          math.sqrt(math.max(-Q, 0.0)) *
                          (math.cos(phi) - 1.7320508f * math.sin(phi));

            return math.sqrt(math.max(chiW, 0.0));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double MaxDeflection(double M, double gamma)
        {
            if (M <= 1.0)
                return 0.0;
            double sinBeta = CalculateSinMaxShockAngle(M, gamma);
            double beta = math.asin(math.clamp(sinBeta, 0.0, 1.0));
            double m2s2 = M * M * sinBeta * sinBeta;
            return math.atan(2.0 / math.tan(beta) * (m2s2 - 1.0) /
                             (M * M * (gamma + math.cos(2.0 * beta)) + 2.0));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double DetachedLeadingEdgeShare(double M, double angle, double tanSweepLE, double gamma)
        {
            if (math.isnan(tanSweepLE) || angle <= 0.0)
                return 0.0;

            double hypersonic = math.clamp(M * math.sin(math.min(angle, 0.5 * PI)) - 1.0, 0.0, 1.0);
            if (hypersonic <= 0.0)
                return 0.0;
            hypersonic *= hypersonic * (3.0 - 2.0 * hypersonic);

            double cosSweep = 1.0 / math.sqrt(1.0 + tanSweepLE * tanSweepLE);
            double sinA = math.sin(angle);
            double cosA = math.cos(angle);
            double normalMach = M * math.sqrt(sinA * sinA + cosA * cosA * cosSweep * cosSweep);
            double turn = math.atan(math.tan(math.min(angle, 1.5)) / cosSweep);
            double maxTurn = MaxDeflection(normalMach, gamma);
            double detached = math.clamp((turn - maxTurn) / (5.0 * Deg2Rad) + 1.0, 0.0, 1.0);
            detached *= detached * (3.0 - 2.0 * detached);
            return detached * hypersonic;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double ShockWaveCalculation(
            double angle,
            double inM,
            out double outM,
            double maxSinBeta,
            double minSinBeta,
            double gamma,
            byte modelFixes,
            byte newtonianDetachedWing)
        {
            double sinBeta = CalculateSinWeakObliqueShockAngle(inM, gamma, angle);
            if (math.isnan(sinBeta))
                sinBeta = maxSinBeta;

            if (modelFixes != 0)
                sinBeta = math.clamp(sinBeta, minSinBeta, maxSinBeta);

            double normalInM = sinBeta * inM;
            if (normalInM < 1.0)
                normalInM = 1.0;

            if (newtonianDetachedWing != 0)
            {
                outM = ObliqueShockDownstreamMach(inM, sinBeta, gamma);
            }
            else
            {
                double tanM = inM * math.sqrt(math.clamp(1.0 - sinBeta * sinBeta, 0.0, 1.0));
                double normalOutM = MachBehindShockCalc(normalInM, gamma);
                outM = math.sqrt(normalOutM * normalOutM + tanM * tanM);
            }

            return PressureBehindShockCalc(normalInM, gamma);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double PMExpansionCalculation(
            double angle,
            double inM,
            out double outM,
            double gamma,
            double maxPmTurnAngle,
            BurstCurveSegment* pmMachSegs,
            int pmMachCount,
            BurstCurveSegment* pmAngleSegs,
            int pmAngleCount)
        {
            if (inM < 1.0)
                inM = 1.0;
            double nu1 = AeroSectionBurstKernels.EvaluateCurve(pmMachSegs, pmMachCount, (float)inM);
            double theta = angle * Rad2Deg;
            double nu2 = nu1 + theta;
            if (nu2 >= maxPmTurnAngle)
                nu2 = maxPmTurnAngle;
            outM = AeroSectionBurstKernels.EvaluateCurve(pmAngleSegs, pmAngleCount, (float)nu2);

            return StagnationPressureCalc(inM, gamma) / StagnationPressureCalc(outM, gamma);
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(SupersonicPressureDiffDelegate))]
        private static double SupersonicPressureDiffImpl(
            double M,
            double AoA,
            double tanSweepLE,
            double gamma,
            byte modelFixes,
            byte newtonianDetachedWing,
            double maxPmTurnAngle,
            BurstCurveSegment* pmMachSegs,
            int pmMachCount,
            BurstCurveSegment* pmAngleSegs,
            int pmAngleCount)
        {
            double maxSinBeta = CalculateSinMaxShockAngle(M, gamma);
            double minSinBeta = 1.0 / M;
            double absAoA = math.abs(AoA);

            // Region 1: upper surface ahead of max thickness
            double angle1 = HalfAngle - absAoA;
            double M1;
            double p1 = angle1 >= 0.0
                            ? ShockWaveCalculation(angle1, M, out M1, maxSinBeta, minSinBeta, gamma, modelFixes, newtonianDetachedWing)
                            : PMExpansionCalculation(math.abs(angle1), M, out M1, gamma, maxPmTurnAngle, pmMachSegs, pmMachCount, pmAngleSegs, pmAngleCount);

            // Region 2: upper surface behind max thickness
            double p2 = PMExpansionCalculation(2.0 * HalfAngle, M1, out _, gamma, maxPmTurnAngle, pmMachSegs, pmMachCount, pmAngleSegs, pmAngleCount) * p1;

            // Region 3: lower surface ahead of max thickness
            double angle3 = HalfAngle + absAoA;
            double p3 = ShockWaveCalculation(angle3, M, out double M3, maxSinBeta, minSinBeta, gamma, modelFixes, newtonianDetachedWing);

            // Region 4: lower surface behind max thickness
            double p4 = PMExpansionCalculation(2.0 * HalfAngle, M3, out _, gamma, maxPmTurnAngle, pmMachSegs, pmMachCount, pmAngleSegs, pmAngleCount) * p3;

            // Past leading-edge shock detachment: modified Newtonian on lower surface
            double newtonian = DetachedLeadingEdgeShare(M, absAoA + HalfAngle, tanSweepLE, gamma);
            if (newtonian > 0.0)
            {
                double q = 0.5 * gamma * M * M;
                double cpMax = (RayleighPitotTubeStagPressure(M, gamma) - 1.0) / q;
                double s3 = math.sin(angle3);
                double s4 = math.sin(math.max(absAoA - HalfAngle, 0.0));
                p3 += newtonian * (1.0 + cpMax * s3 * s3 * q - p3);
                p4 += newtonian * (1.0 + cpMax * s4 * s4 * q - p4);
            }

            return (p3 + p4 - (p1 + p2)) * 0.5;
        }
    }
}
