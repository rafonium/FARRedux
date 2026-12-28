using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using AOT;
using Unity.Burst;
using Unity.Mathematics;

namespace FerramAerospaceResearch.Geometry.Hydro
{
    /// <summary>
    /// Burst-compiled BVH construction, ray intersection (<c>AnyHit</c>, <c>NearestHit</c>),
    /// and O(T_a log T_b) mesh contact detection (<c>ComputeContacts</c>) for <c>TriangleBvh</c>
    /// and <c>PartHydrodynamics</c>.
    /// Uses stack-allocated traversal stacks (100% thread-safe, zero heap allocations) with a
    /// transparent identical C# fallback outside Unity.
    /// </summary>
    [BurstCompile]
    public static unsafe class BvhBurstKernels
    {
        private const int LeafSize = 4;
        private const int MaxStack = 128;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate int BuildDelegate(
            float3* a,
            float3* e1,
            float3* e2,
            int triCount,
            BvhNode* outNodes,
            BvhTri* outTris,
            float3* scratchCentroids);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate byte AnyHitDelegate(
            BvhNode* nodes,
            BvhTri* tris,
            int triCount,
            float3* o,
            float3* d,
            int skip,
            float tMax);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate float NearestHitDelegate(
            BvhNode* nodes,
            BvhTri* tris,
            int triCount,
            float3* o,
            float3* d,
            int skip);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate void ComputeContactsDelegate(
            float3* srcVerts,
            int* srcTris,
            int srcTriCount,
            float4x4* toOther,
            float3* otherBoundsMin,
            float3* otherBoundsMax,
            BvhNode* otherNodes,
            BvhTri* otherTris,
            int otherTriCount,
            float contactProbe,
            float contactTouch,
            int* outContacts,
            int* outContactCount,
            int* outDry,
            int* outDryCount);

        private static bool initialized;
        private static readonly object initLock = new object();
        private static FunctionPointer<BuildDelegate> buildFn;
        private static FunctionPointer<AnyHitDelegate> anyHitFn;
        private static FunctionPointer<NearestHitDelegate> nearestHitFn;
        private static FunctionPointer<ComputeContactsDelegate> computeContactsFn;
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
                        buildFn = BurstCompiler.CompileFunctionPointer<BuildDelegate>(BuildImpl);
                        anyHitFn = BurstCompiler.CompileFunctionPointer<AnyHitDelegate>(AnyHitImpl);
                        nearestHitFn = BurstCompiler.CompileFunctionPointer<NearestHitDelegate>(NearestHitImpl);
                        computeContactsFn = BurstCompiler.CompileFunctionPointer<ComputeContactsDelegate>(ComputeContactsImpl);
                        burstActive = buildFn.IsCreated && anyHitFn.IsCreated &&
                                      nearestHitFn.IsCreated && computeContactsFn.IsCreated;
                    }
                }
                catch
                {
                    burstActive = false;
                }

                initialized = true;
            }
        }

        public static int Build(
            float3* a,
            float3* e1,
            float3* e2,
            int triCount,
            BvhNode* outNodes,
            BvhTri* outTris,
            float3* scratchCentroids)
        {
            EnsureInitialized();
            if (burstActive)
                return buildFn.Invoke(a, e1, e2, triCount, outNodes, outTris, scratchCentroids);
            return BuildImpl(a, e1, e2, triCount, outNodes, outTris, scratchCentroids);
        }

        public static bool AnyHit(
            BvhNode* nodes,
            BvhTri* tris,
            int triCount,
            float3 o,
            float3 d,
            int skip,
            float tMax)
        {
            EnsureInitialized();
            byte hit = burstActive
                           ? anyHitFn.Invoke(nodes, tris, triCount, &o, &d, skip, tMax)
                           : AnyHitImpl(nodes, tris, triCount, &o, &d, skip, tMax);
            return hit != 0;
        }

        public static float NearestHit(
            BvhNode* nodes,
            BvhTri* tris,
            int triCount,
            float3 o,
            float3 d,
            int skip)
        {
            EnsureInitialized();
            if (burstActive)
                return nearestHitFn.Invoke(nodes, tris, triCount, &o, &d, skip);
            return NearestHitImpl(nodes, tris, triCount, &o, &d, skip);
        }

        public static void ComputeContacts(
            float3* srcVerts,
            int* srcTris,
            int srcTriCount,
            ref float4x4 toOther,
            float3 otherBoundsMin,
            float3 otherBoundsMax,
            BvhNode* otherNodes,
            BvhTri* otherTris,
            int otherTriCount,
            float contactProbe,
            float contactTouch,
            int* outContacts,
            out int contactCount,
            int* outDry,
            out int dryCount)
        {
            EnsureInitialized();
            int cCount = 0;
            int dCount = 0;
            fixed (float4x4* matPtr = &toOther)
            {
                if (burstActive)
                {
                    computeContactsFn.Invoke(
                        srcVerts, srcTris, srcTriCount, matPtr, &otherBoundsMin, &otherBoundsMax,
                        otherNodes, otherTris, otherTriCount, contactProbe, contactTouch,
                        outContacts, &cCount, outDry, &dCount);
                }
                else
                {
                    ComputeContactsImpl(
                        srcVerts, srcTris, srcTriCount, matPtr, &otherBoundsMin, &otherBoundsMax,
                        otherNodes, otherTris, otherTriCount, contactProbe, contactTouch,
                        outContacts, &cCount, outDry, &dCount);
                }
            }

            contactCount = cCount;
            dryCount = dCount;
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(BuildDelegate))]
        private static int BuildImpl(
            float3* a,
            float3* e1,
            float3* e2,
            int triCount,
            BvhNode* outNodes,
            BvhTri* outTris,
            float3* scratchCentroids)
        {
            if (triCount <= 0)
                return 0;

            const float inv3 = 1f / 3f;
            for (int i = 0; i < triCount; i++)
            {
                float3 p0 = a[i];
                float3 f1 = e1[i];
                float3 f2 = e2[i];
                outTris[i] = new BvhTri
                {
                    A = p0,
                    E1 = f1,
                    E2 = f2,
                    OrigIndex = i
                };
                scratchCentroids[i] = p0 + (f1 + f2) * inv3;
            }

            int* stackParent = stackalloc int[MaxStack];
            int* stackFrom = stackalloc int[MaxStack];
            int* stackTo = stackalloc int[MaxStack];
            int sp = 0;

            int nodeCount = 0;
            int parentToLinkRight = -1;
            int from = 0;
            int to = triCount;

            while (true)
            {
                int node = nodeCount++;
                if (parentToLinkRight >= 0)
                    outNodes[parentToLinkRight].RightOrCount = -node;

                float3 lo = new float3(float.PositiveInfinity);
                float3 hi = new float3(float.NegativeInfinity);
                float3 clo = lo;
                float3 chi = hi;

                for (int i = from; i < to; i++)
                {
                    BvhTri tr = outTris[i];
                    float3 p0 = tr.A;
                    float3 p1 = p0 + tr.E1;
                    float3 p2 = p0 + tr.E2;
                    lo = math.min(lo, math.min(p0, math.min(p1, p2)));
                    hi = math.max(hi, math.max(p0, math.max(p1, p2)));
                    float3 c = scratchCentroids[i];
                    clo = math.min(clo, c);
                    chi = math.max(chi, c);
                }

                outNodes[node].Min = lo;
                outNodes[node].Max = hi;

                int count = to - from;
                if (count <= LeafSize)
                {
                    outNodes[node].First = from;
                    outNodes[node].RightOrCount = count;
                    if (sp == 0)
                        break;
                    sp--;
                    parentToLinkRight = stackParent[sp];
                    from = stackFrom[sp];
                    to = stackTo[sp];
                    continue;
                }

                float3 ext = chi - clo;
                int mid = from;
                if (sp >= MaxStack - 32)
                {
                    mid = (from + to) >> 1;
                }
                else if (ext.x >= ext.y && ext.x >= ext.z)
                {
                    float split = 0.5f * (clo.x + chi.x);
                    for (int i = from; i < to; i++)
                    {
                        if (scratchCentroids[i].x < split)
                        {
                            BvhTri tmpT = outTris[i];
                            outTris[i] = outTris[mid];
                            outTris[mid] = tmpT;
                            float3 tmpC = scratchCentroids[i];
                            scratchCentroids[i] = scratchCentroids[mid];
                            scratchCentroids[mid] = tmpC;
                            mid++;
                        }
                    }
                }
                else if (ext.y >= ext.z)
                {
                    float split = 0.5f * (clo.y + chi.y);
                    for (int i = from; i < to; i++)
                    {
                        if (scratchCentroids[i].y < split)
                        {
                            BvhTri tmpT = outTris[i];
                            outTris[i] = outTris[mid];
                            outTris[mid] = tmpT;
                            float3 tmpC = scratchCentroids[i];
                            scratchCentroids[i] = scratchCentroids[mid];
                            scratchCentroids[mid] = tmpC;
                            mid++;
                        }
                    }
                }
                else
                {
                    float split = 0.5f * (clo.z + chi.z);
                    for (int i = from; i < to; i++)
                    {
                        if (scratchCentroids[i].z < split)
                        {
                            BvhTri tmpT = outTris[i];
                            outTris[i] = outTris[mid];
                            outTris[mid] = tmpT;
                            float3 tmpC = scratchCentroids[i];
                            scratchCentroids[i] = scratchCentroids[mid];
                            scratchCentroids[mid] = tmpC;
                            mid++;
                        }
                    }
                }

                if (mid == from || mid == to)
                    mid = (from + to) >> 1;

                // Defer right subtree; descend immediately into left child (node + 1)
                stackParent[sp] = node;
                stackFrom[sp] = mid;
                stackTo[sp] = to;
                sp++;

                parentToLinkRight = -1;
                to = mid;
            }

            return nodeCount;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static float Enter(in BvhNode node, float3 o, float3 invD)
        {
            float t0 = 0f;
            float t1 = float.PositiveInfinity;

            // X slab
            float lo = node.Min.x;
            float hi = node.Max.x;
            float ta = (lo - o.x) * invD.x;
            float tb = (hi - o.x) * invD.x;
            if (math.isnan(ta) || math.isnan(tb))
            {
                if (o.x < lo || o.x > hi)
                    return float.PositiveInfinity;
            }
            else
            {
                if (ta > tb) { float s = ta; ta = tb; tb = s; }
                if (ta > t0) t0 = ta;
                if (tb < t1) t1 = tb;
                if (t0 > t1) return float.PositiveInfinity;
            }

            // Y slab
            lo = node.Min.y;
            hi = node.Max.y;
            ta = (lo - o.y) * invD.y;
            tb = (hi - o.y) * invD.y;
            if (math.isnan(ta) || math.isnan(tb))
            {
                if (o.y < lo || o.y > hi)
                    return float.PositiveInfinity;
            }
            else
            {
                if (ta > tb) { float s = ta; ta = tb; tb = s; }
                if (ta > t0) t0 = ta;
                if (tb < t1) t1 = tb;
                if (t0 > t1) return float.PositiveInfinity;
            }

            // Z slab
            lo = node.Min.z;
            hi = node.Max.z;
            ta = (lo - o.z) * invD.z;
            tb = (hi - o.z) * invD.z;
            if (math.isnan(ta) || math.isnan(tb))
            {
                if (o.z < lo || o.z > hi)
                    return float.PositiveInfinity;
            }
            else
            {
                if (ta > tb) { float s = ta; ta = tb; tb = s; }
                if (ta > t0) t0 = ta;
                if (tb < t1) t1 = tb;
                if (t0 > t1) return float.PositiveInfinity;
            }

            return t0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool HitTri(in BvhTri tri, float3 o, float3 d, out float t)
        {
            t = 0f;
            float3 p = math.cross(d, tri.E2);
            float det = math.dot(tri.E1, p);
            if (math.abs(det) < 1e-12f)
                return false;
            float invDet = 1f / det;
            float3 s = o - tri.A;
            float u = math.dot(s, p) * invDet;
            if (u < 0f || u > 1f)
                return false;
            float3 q = math.cross(s, tri.E1);
            float v = math.dot(d, q) * invDet;
            if (v < 0f || u + v > 1f)
                return false;
            t = math.dot(tri.E2, q) * invDet;
            return true;
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(AnyHitDelegate))]
        private static byte AnyHitImpl(
            BvhNode* nodes,
            BvhTri* tris,
            int triCount,
            float3* oPtr,
            float3* dPtr,
            int skip,
            float tMax)
        {
            if (triCount <= 0)
                return 0;

            float3 o = *oPtr;
            float3 d = *dPtr;
            float3 invD = new float3(1f / d.x, 1f / d.y, 1f / d.z);

            int* stack = stackalloc int[MaxStack];
            int sp = 0;

            float tRoot = Enter(in nodes[0], o, invD);
            if (tRoot <= tMax && tRoot < float.PositiveInfinity)
                stack[sp++] = 0;

            while (sp > 0)
            {
                int nodeIdx = stack[--sp];
                BvhNode node = nodes[nodeIdx];
                if (node.RightOrCount > 0)
                {
                    int first = node.First;
                    int end = first + node.RightOrCount;
                    for (int i = first; i < end; i++)
                    {
                        if (tris[i].OrigIndex != skip &&
                            HitTri(in tris[i], o, d, out float t) &&
                            t > 1e-4f && t < tMax)
                        {
                            return 1;
                        }
                    }

                    continue;
                }

                int leftIdx = nodeIdx + 1;
                int rightIdx = -node.RightOrCount;
                float tl = Enter(in nodes[leftIdx], o, invD);
                float tr = Enter(in nodes[rightIdx], o, invD);
                if (tl > tMax) tl = float.PositiveInfinity;
                if (tr > tMax) tr = float.PositiveInfinity;

                if (tl <= tr)
                {
                    if (tr < float.PositiveInfinity && sp < MaxStack) stack[sp++] = rightIdx;
                    if (tl < float.PositiveInfinity && sp < MaxStack) stack[sp++] = leftIdx;
                }
                else
                {
                    if (tl < float.PositiveInfinity && sp < MaxStack) stack[sp++] = leftIdx;
                    if (tr < float.PositiveInfinity && sp < MaxStack) stack[sp++] = rightIdx;
                }
            }

            return 0;
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(NearestHitDelegate))]
        private static float NearestHitImpl(
            BvhNode* nodes,
            BvhTri* tris,
            int triCount,
            float3* oPtr,
            float3* dPtr,
            int skip)
        {
            float best = float.PositiveInfinity;
            if (triCount <= 0)
                return best;

            float3 o = *oPtr;
            float3 d = *dPtr;
            float3 invD = new float3(1f / d.x, 1f / d.y, 1f / d.z);

            int* stack = stackalloc int[MaxStack];
            int sp = 0;

            if (Enter(in nodes[0], o, invD) < best)
                stack[sp++] = 0;

            while (sp > 0)
            {
                int nodeIdx = stack[--sp];
                BvhNode node = nodes[nodeIdx];
                if (node.RightOrCount > 0)
                {
                    int first = node.First;
                    int end = first + node.RightOrCount;
                    for (int i = first; i < end; i++)
                    {
                        if (tris[i].OrigIndex != skip &&
                            HitTri(in tris[i], o, d, out float t) &&
                            t > 1e-4f && t < best)
                        {
                            best = t;
                        }
                    }

                    continue;
                }

                int leftIdx = nodeIdx + 1;
                int rightIdx = -node.RightOrCount;
                float tl = Enter(in nodes[leftIdx], o, invD);
                float tr = Enter(in nodes[rightIdx], o, invD);

                if (tl <= tr)
                {
                    if (tr < best && sp < MaxStack) stack[sp++] = rightIdx;
                    if (tl < best && sp < MaxStack) stack[sp++] = leftIdx;
                }
                else
                {
                    if (tl < best && sp < MaxStack) stack[sp++] = leftIdx;
                    if (tr < best && sp < MaxStack) stack[sp++] = rightIdx;
                }
            }

            return best;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool BvhInside(BvhNode* nodes, BvhTri* tris, int triCount, float3 q)
        {
            if (triCount <= 0)
                return false;

            float3 dir = new float3(0.3713907f, 0.5570860f, 0.7427813f);
            float3 invD = new float3(1f / 0.3713907f, 1f / 0.5570860f, 1f / 0.7427813f);

            int* stack = stackalloc int[MaxStack];
            int sp = 0;
            if (Enter(in nodes[0], q, invD) < float.PositiveInfinity)
                stack[sp++] = 0;

            int crossings = 0;
            while (sp > 0)
            {
                int nodeIdx = stack[--sp];
                BvhNode node = nodes[nodeIdx];
                if (node.RightOrCount > 0)
                {
                    int first = node.First;
                    int end = first + node.RightOrCount;
                    for (int i = first; i < end; i++)
                    {
                        if (HitTri(in tris[i], q, dir, out float t) && t > 0f)
                            crossings++;
                    }

                    continue;
                }

                int leftIdx = nodeIdx + 1;
                int rightIdx = -node.RightOrCount;
                if (Enter(in nodes[rightIdx], q, invD) < float.PositiveInfinity && sp < MaxStack)
                    stack[sp++] = rightIdx;
                if (Enter(in nodes[leftIdx], q, invD) < float.PositiveInfinity && sp < MaxStack)
                    stack[sp++] = leftIdx;
            }

            return (crossings & 1) == 1;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool BvhFacesAgainst(
            BvhNode* nodes,
            BvhTri* tris,
            int triCount,
            float3 q,
            float3 n,
            float contactTouch)
        {
            if (triCount <= 0 || math.lengthsq(n) < 1e-10f)
                return false;

            // Prune BVH boxes along the short segment [q - pad*n, q + pad*n], then evaluate exact Ray(q, n) on leaves.
            float pad = contactTouch + 1e-4f;
            float3 segStart = q - n * pad;
            float segLen = 2f * pad;
            float3 invD = new float3(1f / n.x, 1f / n.y, 1f / n.z);

            int* stack = stackalloc int[MaxStack];
            int sp = 0;
            float tRoot = Enter(in nodes[0], segStart, invD);
            if (tRoot <= segLen && tRoot < float.PositiveInfinity)
                stack[sp++] = 0;

            while (sp > 0)
            {
                int nodeIdx = stack[--sp];
                BvhNode node = nodes[nodeIdx];
                if (node.RightOrCount > 0)
                {
                    int first = node.First;
                    int end = first + node.RightOrCount;
                    for (int i = first; i < end; i++)
                    {
                        BvhTri tri = tris[i];
                        float3 fn = math.cross(tri.E1, tri.E2);
                        if (math.dot(fn, n) > -0.5f * math.length(fn))
                            continue;
                        if (HitTri(in tri, q, n, out float d) && math.abs(d) < contactTouch)
                            return true;
                    }

                    continue;
                }

                int leftIdx = nodeIdx + 1;
                int rightIdx = -node.RightOrCount;
                float tl = Enter(in nodes[leftIdx], segStart, invD);
                float tr = Enter(in nodes[rightIdx], segStart, invD);
                if (tr <= segLen && tr < float.PositiveInfinity && sp < MaxStack)
                    stack[sp++] = rightIdx;
                if (tl <= segLen && tl < float.PositiveInfinity && sp < MaxStack)
                    stack[sp++] = leftIdx;
            }

            return false;
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(ComputeContactsDelegate))]
        private static void ComputeContactsImpl(
            float3* srcVerts,
            int* srcTris,
            int srcTriCount,
            float4x4* toOtherPtr,
            float3* otherBoundsMinPtr,
            float3* otherBoundsMaxPtr,
            BvhNode* otherNodes,
            BvhTri* otherTris,
            int otherTriCount,
            float contactProbe,
            float contactTouch,
            int* outContacts,
            int* outContactCount,
            int* outDry,
            int* outDryCount)
        {
            float4x4 m = *toOtherPtr;
            float3 c0 = m.c0.xyz;
            float3 c1 = m.c1.xyz;
            float3 c2 = m.c2.xyz;
            float3 c3 = m.c3.xyz;
            float3 bMin = *otherBoundsMinPtr;
            float3 bMax = *otherBoundsMaxPtr;

            int cCount = 0;
            int dCount = 0;
            const float inv3 = 1f / 3f;

            for (int f = 0; f < srcTriCount; f++)
            {
                int baseIdx = f * 3;
                float3 a = srcVerts[srcTris[baseIdx]];
                float3 b = srcVerts[srcTris[baseIdx + 1]];
                float3 cc = srcVerts[srcTris[baseIdx + 2]];
                float3 n = math.cross(b - a, cc - a);
                float nSq = math.lengthsq(n);
                if (nSq < 1e-12f)
                {
                    outDry[dCount++] = f;
                    continue;
                }

                float3 mid = (a + b + cc) * inv3;
                float3 probePt = mid + (n / math.sqrt(nSq)) * contactProbe;
                float3 q = c0 * probePt.x + c1 * probePt.y + c2 * probePt.z + c3;

                if (q.x < bMin.x || q.x > bMax.x ||
                    q.y < bMin.y || q.y > bMax.y ||
                    q.z < bMin.z || q.z > bMax.z)
                    continue;

                if (!BvhInside(otherNodes, otherTris, otherTriCount, q))
                    continue;

                outContacts[cCount++] = f;

                float3 midOther = c0 * mid.x + c1 * mid.y + c2 * mid.z + c3;
                float3 nOtherRaw = c0 * n.x + c1 * n.y + c2 * n.z;
                float nOtherMag = math.length(nOtherRaw);
                float3 nOther = nOtherMag > 1E-05f ? nOtherRaw / nOtherMag : float3.zero;

                if (!BvhFacesAgainst(otherNodes, otherTris, otherTriCount, midOther, nOther, contactTouch))
                    outDry[dCount++] = f;
            }

            *outContactCount = cCount;
            *outDryCount = dCount;
        }
    }
}
