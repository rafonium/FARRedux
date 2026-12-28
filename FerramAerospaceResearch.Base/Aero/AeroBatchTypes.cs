using System.Runtime.InteropServices;
using Unity.Mathematics;

namespace FerramAerospaceResearch.Aero
{
    /// <summary>
    /// Pre-baked single-precision cubic Hermite segment exported from an <c>ExactCurve</c>
    /// for lock-free, allocation-free Burst evaluation.
    /// The final element holds the endpoint <see cref="Time"/> and <see cref="Value"/> (with zero C0/C1/C2).
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct BurstCurveSegment
    {
        public float Time;
        public float Value;
        public float C0;
        public float C1;
        public float C2;
    }

    public static class AeroSectionFlags
    {
        public const byte SlenderOn = 1 << 0;
        public const byte SupBodyOn = 1 << 1;
        public const byte NewtonOn = 1 << 2;
        public const byte FaceNormalOn = 1 << 3;
        public const byte CrossflowFiniteLengthOn = 1 << 4;
    }

    /// <summary>
    /// Per-section invariant parameters evaluated once per tick/condition on the managed side
    /// (covering <c>FARFloatCurve</c>, base rocket plumes, and live <c>FARDebugValues</c> flags)
    /// and consumed by <see cref="AeroSectionBurstKernels"/> across all entries belonging to the section.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct AeroSectionHeader
    {
        public double SkinFrictionForce;
        public double XForceAoA0;
        public double XForceAoA180;
        public double BaseDragTotal;
        public double SupBodyDelta;

        public float PotentialFlowNormalForce;
        public float SlenderBodyNormalForce;
        public float ViscCrossflowDrag;
        public float FlatnessRatio;
        public float InvFlatnessRatio;
        public float Diameter;
        public float CrossflowEta;

        public float NewtonXLo;
        public float NewtonXHi;
        public float NewtonYLo;
        public float NewtonYHi;
        public float NewtonBreadthX;
        public float NewtonBreadthY;

        public float MomentFactorFwd;
        public float MomentFactorBack;
        public float RollDampingMoment;

        public byte Flags;
    }

    /// <summary>
    /// Static per-(section, part) geometric record baked once when voxelization produces new aero sections.
    /// Stored contiguously across all sections of a vessel for linear cache-friendly Burst traversal.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct AeroPartSectionEntry
    {
        public int SectionIndex;
        public int PartIndex;
        public float DragFactor;

        public float3 CentroidPartSpace;
        public float3 XRefVectorPartSpace;
        public float3 NRefVectorPartSpace;
        public float3 AxisPartSpace;
        public float3 SlenderAxisPartSpace;
        public float3 SxPartSpace;
        public float3 SyPartSpace;
    }

    /// <summary>
    /// Per-tick kinematic state uploaded once per active part before flight batch evaluation.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct AeroPartKinematics
    {
        public float3 LocalVel;
        public float3 LocalAngVel;
        public float3 CoMOffset;
        public byte Valid;
        public byte HasForceModifier;
    }

    /// <summary>
    /// Accumulated part-local aero force and torque (including cross(centroid - CoMOffset, force))
    /// produced by <see cref="AeroSectionBurstKernels.EvaluateFlightBatch"/>.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct AeroPartForceAccum
    {
        public float3 LocalForce;
        public float3 LocalTorque;
    }

    /// <summary>
    /// Per-part transform and angular velocity state for prediction / snapshot / sweep batch evaluation.
    /// Mirrors Unity <c>Transform</c> / <c>FrozenPartTransform</c> semantics exactly.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct AeroPredictionPartState
    {
        public float4x4 WorldToLocal;
        public float4x4 LocalToWorld;
        public quaternion Rotation;
        public float3 LocalAngVel;
        public float3 CoMOffset;
        public byte Valid;
    }

    /// <summary>
    /// Accumulated world-space prediction result matching <c>FARCenterQuery</c> accumulation semantics.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct AeroPredictionResult
    {
        public double3 Force;
        public double3 Torque;
        public double3 Pos;
        public double Amount;
    }
}
