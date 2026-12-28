using System.Runtime.InteropServices;
using Unity.Mathematics;

namespace FerramAerospaceResearch.Geometry.Hydro
{
    /// <summary>
    /// Compact 32-byte BVH node (2 nodes per 64-byte cache line) in DFS pre-order layout.
    /// When <see cref="RightOrCount"/> &gt; 0, this node is a leaf referencing
    /// <c>BvhTri[First .. First + RightOrCount - 1]</c>.
    /// When <see cref="RightOrCount"/> &lt;= 0, this node is an internal node whose left child
    /// is implicitly <c>nodeIndex + 1</c> and whose right child is <c>-RightOrCount</c>.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct BvhNode
    {
        public float3 Min;
        public int First;
        public float3 Max;
        public int RightOrCount;
    }

    /// <summary>
    /// Contiguous leaf-ordered triangle for cache-coherent Moller-Trumbore ray intersection.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct BvhTri
    {
        public float3 A;
        public float3 E1;
        public float3 E2;
        public int OrigIndex;
    }

    /// <summary>
    /// Compact per-strip summary passed to <see cref="HydroBurstKernels.SumHydrostaticFans"/>.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct HydroStripSummary
    {
        public float Sec;
        public float WakeDepth;
        public float TransomScale;
        public int RunEnd;
        public byte Separated;
    }

    /// <summary>
    /// Output counts and accumulated hydrostatic force/torque from
    /// <see cref="HydroBurstKernels.ClipAndIntegrateHydrostatics"/>.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct HydroGatherOut
    {
        public float3 HsForceSum;
        public float3 HsTorqueSum;
        public int HsCount;
        public int PolyCount;
        public int PolyVertCount;
        public int RimCount;
        public int RimVertCount;
        public int TrianglesTested;
    }
}
