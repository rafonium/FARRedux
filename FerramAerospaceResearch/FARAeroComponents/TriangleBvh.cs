using System;
using FerramAerospaceResearch.Geometry.Hydro;
using Unity.Mathematics;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    /// <summary>
    /// Triangles in a flat, cache-coherent bounding volume hierarchy backed by <see cref="BvhBurstKernels"/>.
    /// Built by splitting centroids at the midpoint of their longest axis down to leaves of 4 contiguous triangles;
    /// traversal uses stack-allocated stacks (100% thread-safe, zero heap allocation per query).
    /// </summary>
    internal sealed class TriangleBvh
    {
        private const int MaxRetainedScratch = 65536;

        [ThreadStatic] private static float3[] tlsCentroids;
        [ThreadStatic] private static BvhNode[] tlsNodes;

        internal readonly BvhNode[] Nodes;
        internal readonly BvhTri[] Tris;
        internal readonly int TriCount;

        /// <summary>The triangles (corner a, edges e1 and e2), indexed as given.</summary>
        public unsafe TriangleBvh(Vector3[] a, Vector3[] e1, Vector3[] e2)
        {
            int n = a != null ? a.Length : 0;
            TriCount = n;
            if (n == 0)
            {
                Nodes = Array.Empty<BvhNode>();
                Tris = Array.Empty<BvhTri>();
                return;
            }

            Tris = new BvhTri[n];
            int maxNodes = 2 * n;

            float3[] centroids = tlsCentroids;
            if (centroids == null || centroids.Length < n)
            {
                centroids = new float3[Math.Max(n, 256)];
                if (centroids.Length <= MaxRetainedScratch)
                    tlsCentroids = centroids;
            }

            BvhNode[] tmpNodes = tlsNodes;
            if (tmpNodes == null || tmpNodes.Length < maxNodes)
            {
                tmpNodes = new BvhNode[Math.Max(maxNodes, 512)];
                if (tmpNodes.Length <= MaxRetainedScratch * 2)
                    tlsNodes = tmpNodes;
            }

            int nodeCount;
            fixed (Vector3* aPtr = a)
            fixed (Vector3* e1Ptr = e1)
            fixed (Vector3* e2Ptr = e2)
            fixed (BvhNode* nodePtr = tmpNodes)
            fixed (BvhTri* triPtr = Tris)
            fixed (float3* centPtr = centroids)
            {
                nodeCount = BvhBurstKernels.Build(
                    (float3*)aPtr,
                    (float3*)e1Ptr,
                    (float3*)e2Ptr,
                    n,
                    nodePtr,
                    triPtr,
                    centPtr);
            }

            Nodes = new BvhNode[nodeCount];
            Array.Copy(tmpNodes, Nodes, nodeCount);
        }

        /// <summary>
        /// Moller and Trumbore's: where the line from o along d meets the triangle (corner a, edges e1 and e2), t along
        /// d (false: it misses it, or runs along its plane).
        /// </summary>
        public static bool Ray(Vector3 o, Vector3 d, Vector3 a, Vector3 e1, Vector3 e2, out float t)
        {
            t = 0;
            Vector3 p = Vector3.Cross(d, e2);
            float det = Vector3.Dot(e1, p);
            if (Math.Abs(det) < 1e-12f)
                return false;
            float invDet = 1 / det;
            Vector3 s = o - a;
            float u = Vector3.Dot(s, p) * invDet;
            if (u < 0 || u > 1)
                return false;
            Vector3 q = Vector3.Cross(s, e1);
            float v = Vector3.Dot(d, q) * invDet;
            if (v < 0 || u + v > 1)
                return false;
            t = Vector3.Dot(e2, q) * invDet;
            return true;
        }

        /// <summary>
        /// How far along the ray from o along d the nearest triangle (not skip) beyond 0.1 mm is (d's length a unit;
        /// infinity: none). AnyHit(o, d, skip, tMax) is NearestHit(o, d, skip) &lt; tMax.
        /// </summary>
        public unsafe float NearestHit(Vector3 o, Vector3 d, int skip)
        {
            if (TriCount == 0)
                return float.PositiveInfinity;
            fixed (BvhNode* nodePtr = Nodes)
            fixed (BvhTri* triPtr = Tris)
            {
                return BvhBurstKernels.NearestHit(
                    nodePtr,
                    triPtr,
                    TriCount,
                    new float3(o.x, o.y, o.z),
                    new float3(d.x, d.y, d.z),
                    skip);
            }
        }

        /// <summary>Whether the ray from o along d meets a triangle (not skip) beyond 0.1 mm (and within tMax, d's length a unit).</summary>
        public unsafe bool AnyHit(Vector3 o, Vector3 d, int skip, float tMax = float.PositiveInfinity)
        {
            if (TriCount == 0)
                return false;
            fixed (BvhNode* nodePtr = Nodes)
            fixed (BvhTri* triPtr = Tris)
            {
                return BvhBurstKernels.AnyHit(
                    nodePtr,
                    triPtr,
                    TriCount,
                    new float3(o.x, o.y, o.z),
                    new float3(d.x, d.y, d.z),
                    skip,
                    tMax);
            }
        }

        /// <summary>
        /// Evaluates contact and dry face sets for <paramref name="srcVerts"/>/<paramref name="srcTris"/>
        /// against this BVH in a single O(T_a log T_b) Burst pass.
        /// </summary>
        internal unsafe void ComputeContacts(
            Vector3[] srcVerts,
            int[] srcTris,
            int srcTriCount,
            Matrix4x4 toOther,
            Bounds expandedOtherBounds,
            float contactProbe,
            float contactTouch,
            int[] outContacts,
            out int contactCount,
            int[] outDry,
            out int dryCount)
        {
            if (TriCount == 0 || srcTriCount == 0)
            {
                contactCount = 0;
                dryCount = 0;
                return;
            }

            float4x4 mat = new float4x4(
                new float4(toOther.m00, toOther.m10, toOther.m20, toOther.m30),
                new float4(toOther.m01, toOther.m11, toOther.m21, toOther.m31),
                new float4(toOther.m02, toOther.m12, toOther.m22, toOther.m32),
                new float4(toOther.m03, toOther.m13, toOther.m23, toOther.m33));
            Vector3 bMin = expandedOtherBounds.min;
            Vector3 bMax = expandedOtherBounds.max;

            fixed (Vector3* vPtr = srcVerts)
            fixed (int* tPtr = srcTris)
            fixed (BvhNode* nodePtr = Nodes)
            fixed (BvhTri* triPtr = Tris)
            fixed (int* cPtr = outContacts)
            fixed (int* dPtr = outDry)
            {
                BvhBurstKernels.ComputeContacts(
                    (float3*)vPtr,
                    tPtr,
                    srcTriCount,
                    ref mat,
                    new float3(bMin.x, bMin.y, bMin.z),
                    new float3(bMax.x, bMax.y, bMax.z),
                    nodePtr,
                    triPtr,
                    TriCount,
                    contactProbe,
                    contactTouch,
                    cPtr,
                    out contactCount,
                    dPtr,
                    out dryCount);
            }
        }
    }
}
