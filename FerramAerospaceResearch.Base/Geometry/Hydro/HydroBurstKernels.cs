using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using AOT;
using Unity.Burst;
using Unity.Mathematics;

namespace FerramAerospaceResearch.Geometry.Hydro
{
    /// <summary>
    /// Burst-compiled per-tick hydrodynamics geometry and integration kernels for
    /// <c>PartHydrodynamics.Gather</c> and <c>VesselHydrodynamics.SolveHull</c>.
    /// </summary>
    [BurstCompile]
    public static unsafe class HydroBurstKernels
    {
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate void TransformDepthsDelegate(
            float3* localVerts,
            float3* worldVerts,
            float* depths,
            int vertCount,
            float4x4* l2w,
            float3* p0,
            float3* up,
            double depth0,
            float* outTop,
            float* outBottom,
            int* outAnyWet);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate void ClipAndIntegrateDelegate(
            float3* worldVerts,
            float* depths,
            int* tris,
            int triCount,
            int capStart,
            float3* com,
            float3* up,
            float scale,
            float rimBand,
            float faceThreshold,
            byte pressure,
            byte foil,
            byte anyContact,
            int stamp,
            int* contactStamp,
            byte* shadow,
            float* dryF,
            float3* hsF,
            float3* hsT,
            float3* hsP,
            float* hsPr,
            int hsStart,
            float3* polyVerts,
            int* polyCounts,
            float3* polyNormals,
            int* polyTris,
            float3* rimVerts,
            int* rimCounts,
            HydroGatherOut* outResult);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate void SumHydrostaticFansDelegate(
            float3* hsF,
            float3* hsT,
            float3* hsP,
            float* hsPr,
            int nHs,
            HydroStripSummary* strips,
            int nStrips,
            float3* p0,
            float3* xHat,
            float3* up,
            float3* hdOrigin,
            float3* hsCom,
            float originDepth,
            float xMin,
            float dx,
            double take,
            double vented,
            double stepSuction,
            byte transomOn,
            double invTransomLen,
            float3* outForce,
            float3* outTorque);

        private static bool initialized;
        private static readonly object initLock = new object();
        private static FunctionPointer<TransformDepthsDelegate> transformDepthsFn;
        private static FunctionPointer<ClipAndIntegrateDelegate> clipAndIntegrateFn;
        private static FunctionPointer<SumHydrostaticFansDelegate> sumFansFn;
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
                        transformDepthsFn = BurstCompiler.CompileFunctionPointer<TransformDepthsDelegate>(TransformDepthsImpl);
                        clipAndIntegrateFn = BurstCompiler.CompileFunctionPointer<ClipAndIntegrateDelegate>(ClipAndIntegrateImpl);
                        sumFansFn = BurstCompiler.CompileFunctionPointer<SumHydrostaticFansDelegate>(SumHydrostaticFansImpl);
                        burstActive = transformDepthsFn.IsCreated && clipAndIntegrateFn.IsCreated && sumFansFn.IsCreated;
                    }
                }
                catch
                {
                    burstActive = false;
                }

                initialized = true;
            }
        }

        public static void TransformAndComputeDepths(
            float3* localVerts,
            float3* worldVerts,
            float* depths,
            int vertCount,
            ref float4x4 l2w,
            float3 p0,
            float3 up,
            double depth0,
            out float top,
            out float bottom,
            out bool anyWet)
        {
            EnsureInitialized();
            float outTop = float.MaxValue;
            float outBottom = float.MinValue;
            int outAny = 0;

            fixed (float4x4* matPtr = &l2w)
            {
                if (burstActive)
                {
                    transformDepthsFn.Invoke(
                        localVerts, worldVerts, depths, vertCount, matPtr, &p0, &up, depth0,
                        &outTop, &outBottom, &outAny);
                }
                else
                {
                    TransformDepthsImpl(
                        localVerts, worldVerts, depths, vertCount, matPtr, &p0, &up, depth0,
                        &outTop, &outBottom, &outAny);
                }
            }

            top = outTop;
            bottom = outBottom;
            anyWet = outAny != 0;
        }

        public static void ClipAndIntegrateHydrostatics(
            float3* worldVerts,
            float* depths,
            int* tris,
            int triCount,
            int capStart,
            float3 com,
            float3 up,
            float scale,
            float rimBand,
            float faceThreshold,
            bool pressure,
            bool foil,
            bool anyContact,
            int stamp,
            int* contactStamp,
            byte* shadow,
            float* dryF,
            float3* hsF,
            float3* hsT,
            float3* hsP,
            float* hsPr,
            int hsStart,
            float3* polyVerts,
            int* polyCounts,
            float3* polyNormals,
            int* polyTris,
            float3* rimVerts,
            int* rimCounts,
            ref HydroGatherOut result)
        {
            EnsureInitialized();
            byte pFlag = pressure ? (byte)1 : (byte)0;
            byte fFlag = foil ? (byte)1 : (byte)0;
            byte cFlag = anyContact ? (byte)1 : (byte)0;

            fixed (HydroGatherOut* resPtr = &result)
            {
                if (burstActive)
                {
                    clipAndIntegrateFn.Invoke(
                        worldVerts, depths, tris, triCount, capStart, &com, &up, scale, rimBand, faceThreshold,
                        pFlag, fFlag, cFlag, stamp, contactStamp, shadow, dryF,
                        hsF, hsT, hsP, hsPr, hsStart,
                        polyVerts, polyCounts, polyNormals, polyTris,
                        rimVerts, rimCounts, resPtr);
                }
                else
                {
                    ClipAndIntegrateImpl(
                        worldVerts, depths, tris, triCount, capStart, &com, &up, scale, rimBand, faceThreshold,
                        pFlag, fFlag, cFlag, stamp, contactStamp, shadow, dryF,
                        hsF, hsT, hsP, hsPr, hsStart,
                        polyVerts, polyCounts, polyNormals, polyTris,
                        rimVerts, rimCounts, resPtr);
                }
            }
        }

        public static void SumHydrostaticFans(
            float3* hsF,
            float3* hsT,
            float3* hsP,
            float* hsPr,
            int nHs,
            HydroStripSummary* strips,
            int nStrips,
            float3 p0,
            float3 xHat,
            float3 up,
            float3 hdOrigin,
            float3 hsCom,
            float originDepth,
            float xMin,
            float dx,
            double take,
            double vented,
            double stepSuction,
            bool transomOn,
            double invTransomLen,
            out float3 outForce,
            out float3 outTorque)
        {
            EnsureInitialized();
            byte tFlag = transomOn ? (byte)1 : (byte)0;
            float3 fSum = float3.zero;
            float3 tSum = float3.zero;

            if (burstActive)
            {
                sumFansFn.Invoke(
                    hsF, hsT, hsP, hsPr, nHs, strips, nStrips,
                    &p0, &xHat, &up, &hdOrigin, &hsCom, originDepth, xMin, dx,
                    take, vented, stepSuction, tFlag, invTransomLen, &fSum, &tSum);
            }
            else
            {
                SumHydrostaticFansImpl(
                    hsF, hsT, hsP, hsPr, nHs, strips, nStrips,
                    &p0, &xHat, &up, &hdOrigin, &hsCom, originDepth, xMin, dx,
                    take, vented, stepSuction, tFlag, invTransomLen, &fSum, &tSum);
            }

            outForce = fSum;
            outTorque = tSum;
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(TransformDepthsDelegate))]
        private static void TransformDepthsImpl(
            float3* localVerts,
            float3* worldVerts,
            float* depths,
            int vertCount,
            float4x4* l2wPtr,
            float3* p0Ptr,
            float3* upPtr,
            double depth0,
            float* outTop,
            float* outBottom,
            int* outAnyWet)
        {
            float4x4 m = *l2wPtr;
            float3 c0 = m.c0.xyz;
            float3 c1 = m.c1.xyz;
            float3 c2 = m.c2.xyz;
            float3 c3 = m.c3.xyz;
            float3 p0 = *p0Ptr;
            float3 up = *upPtr;

            float top = float.MaxValue;
            float bottom = float.MinValue;
            int any = 0;

            for (int i = 0; i < vertCount; i++)
            {
                float3 lv = localVerts[i];
                float3 w = c0 * lv.x + c1 * lv.y + c2 * lv.z + c3;
                worldVerts[i] = w;
                float d = (float)(depth0 - math.dot(w - p0, up));
                depths[i] = d;
                if (d > 0f)
                    any = 1;
                if (d < top)
                    top = d;
                if (d > bottom)
                    bottom = d;
            }

            *outTop = top;
            *outBottom = bottom;
            *outAnyWet = any;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void ClipEdge(
            float3 p, float dp, float3 q, float dq,
            float3* outPts, float* outD, ref int m)
        {
            if (dp > 0f)
            {
                outPts[m] = p;
                outD[m++] = dp;
            }

            if ((dp > 0f) != (dq > 0f))
            {
                float t = dp / (dp - dq);
                outPts[m] = p + (q - p) * t;
                outD[m++] = 0f;
            }
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(ClipAndIntegrateDelegate))]
        private static void ClipAndIntegrateImpl(
            float3* worldVerts,
            float* depths,
            int* tris,
            int triCount,
            int capStart,
            float3* comPtr,
            float3* upPtr,
            float scale,
            float rimBand,
            float faceThreshold,
            byte pressureFlag,
            byte foilFlag,
            byte anyContactFlag,
            int stamp,
            int* contactStamp,
            byte* shadow,
            float* dryF,
            float3* hsF,
            float3* hsT,
            float3* hsP,
            float* hsPr,
            int hsStart,
            float3* polyVerts,
            int* polyCounts,
            float3* polyNormals,
            int* polyTris,
            float3* rimVerts,
            int* rimCounts,
            HydroGatherOut* outResult)
        {
            float3 com = *comPtr;
            float3 up = *upPtr;

            float3* clipPts = stackalloc float3[8];
            float* clipD = stackalloc float[8];
            float3* rimPts1 = stackalloc float3[8];
            float* rimD1 = stackalloc float[8];
            float3* rimPts2 = stackalloc float3[12];
            float* rimD2 = stackalloc float[12];

            float3 hsForceSum = outResult->HsForceSum;
            float3 hsTorqueSum = outResult->HsTorqueSum;
            int hsN = hsStart;
            int polyN = 0;
            int polyVertN = 0;
            int rimN = 0;
            int rimVertN = 0;
            int tested = 0;

            bool pressure = pressureFlag != 0;
            bool foil = foilFlag != 0;
            bool anyContact = anyContactFlag != 0 && contactStamp != null;
            bool checkRim = rimBand > 0f && rimVerts != null && rimCounts != null;

            for (int f = 0; f < triCount; f++)
            {
                int baseIdx = f * 3;
                int ia = tris[baseIdx];
                int ib = tris[baseIdx + 1];
                int ic = tris[baseIdx + 2];
                float da = depths[ia];
                float db = depths[ib];
                float dc = depths[ic];

                bool isContact = anyContact && contactStamp[f] == stamp;
                bool isShadow = shadow != null && shadow[f] != 0;
                float faceDry = dryF != null ? dryF[f] : 0f;

                if (checkRim &&
                    (da <= 0f || db <= 0f || dc <= 0f) &&
                    (da > -rimBand || db > -rimBand || dc > -rimBand) &&
                    f < capStart && !isShadow && !isContact && faceDry < 0.5f)
                {
                    float3 rva = worldVerts[ia];
                    float3 rvb = worldVerts[ib];
                    float3 rvc = worldVerts[ic];
                    float3 rn = math.cross(rvb - rva, rvc - rva);
                    float rnm = math.length(rn);
                    if (rnm >= 1e-9f && -math.dot(rn, up) / rnm > faceThreshold)
                    {
                        int rm1 = 0;
                        ClipEdge(rva, -da, rvb, -db, rimPts1, rimD1, ref rm1);
                        ClipEdge(rvb, -db, rvc, -dc, rimPts1, rimD1, ref rm1);
                        ClipEdge(rvc, -dc, rva, -da, rimPts1, rimD1, ref rm1);
                        if (rm1 >= 3)
                        {
                            int rm2 = 0;
                            for (int j = 0; j < rm1; j++)
                            {
                                int j1 = j + 1 < rm1 ? j + 1 : 0;
                                ClipEdge(rimPts1[j], rimBand - rimD1[j], rimPts1[j1], rimBand - rimD1[j1],
                                         rimPts2, rimD2, ref rm2);
                            }

                            if (rm2 >= 3)
                            {
                                for (int j = 0; j < rm2; j++)
                                    rimVerts[rimVertN++] = rimPts2[j];
                                rimCounts[rimN++] = rm2;
                            }
                        }
                    }
                }

                if (da <= 0f && db <= 0f && dc <= 0f)
                    continue;

                tested++;
                float3 va = worldVerts[ia];
                float3 vb = worldVerts[ib];
                float3 vc = worldVerts[ic];
                float3 n = math.cross(vb - va, vc - va);
                float n2 = math.lengthsq(n);
                if (n2 < 1e-12f)
                    continue;

                n *= 1f / math.sqrt(n2);

                int m = 0;
                ClipEdge(va, da, vb, db, clipPts, clipD, ref m);
                ClipEdge(vb, db, vc, dc, clipPts, clipD, ref m);
                ClipEdge(vc, dc, va, da, clipPts, clipD, ref m);
                if (m < 3)
                    continue;

                if (pressure)
                {
                    float dryness = !isContact ? faceDry : 0f;
                    float3 pn = n;
                    if (dryness > 0f)
                    {
                        float nu = math.dot(n, up) * dryness;
                        pn = n - up * nu;
                    }

                    float3 o = clipPts[0];
                    float po = clipD[0];
                    float3 ro = o - com;
                    const float inv3 = 1f / 3f;
                    const float inv12 = 1f / 12f;

                    for (int j = 1; j + 1 < m; j++)
                    {
                        float3 q1 = clipPts[j];
                        float3 q2 = clipPts[j + 1];
                        float ta = 0.5f * math.dot(math.cross(q1 - o, q2 - o), n);
                        if (ta <= 0f)
                            continue;
                        float p1 = clipD[j];
                        float p2 = clipD[j + 1];
                        float ps = po + p1 + p2;
                        if (ps <= 0f)
                            continue;

                        float3 r1 = q1 - com;
                        float3 r2 = q2 - com;
                        float mk = ta * inv12 * scale;
                        float3 ms = (po * ro + p1 * r1 + p2 * r2 + ps * (ro + r1 + r2)) * mk;
                        float fs = scale * ta * ps * inv3;
                        float3 hf = -pn * fs;
                        float3 ht = -math.cross(ms, pn);

                        hsF[hsN] = hf;
                        hsT[hsN] = ht;
                        hsP[hsN] = (o + q1 + q2) * inv3;
                        hsPr[hsN++] = scale * ps * inv3;

                        hsForceSum += hf;
                        hsTorqueSum += ht;
                    }
                }

                if (foil || f >= capStart || isContact || isShadow || faceDry >= 0.5f)
                    continue;

                for (int j = 0; j < m; j++)
                    polyVerts[polyVertN++] = clipPts[j];
                polyCounts[polyN] = m;
                polyNormals[polyN] = n;
                polyTris[polyN++] = f;
            }

            outResult->HsForceSum = hsForceSum;
            outResult->HsTorqueSum = hsTorqueSum;
            outResult->HsCount = hsN;
            outResult->PolyCount = polyN;
            outResult->PolyVertCount = polyVertN;
            outResult->RimCount = rimN;
            outResult->RimVertCount = rimVertN;
            outResult->TrianglesTested = tested;
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(SumHydrostaticFansDelegate))]
        private static void SumHydrostaticFansImpl(
            float3* hsF,
            float3* hsT,
            float3* hsP,
            float* hsPr,
            int nHs,
            HydroStripSummary* strips,
            int nStrips,
            float3* p0Ptr,
            float3* xHatPtr,
            float3* upPtr,
            float3* hdOriginPtr,
            float3* hsComPtr,
            float originDepth,
            float xMin,
            float dx,
            double take,
            double vented,
            double stepSuction,
            byte transomOnFlag,
            double invTransomLen,
            float3* outForce,
            float3* outTorque)
        {
            float3 p0 = *p0Ptr;
            float3 xHat = *xHatPtr;
            float3 up = *upPtr;
            float3 hdOrigin = *hdOriginPtr;
            float3 hsCom = *hsComPtr;
            float invDx = 1f / dx;
            int lastStrip = nStrips - 1;
            bool transomOn = transomOnFlag != 0;

            float3 sf = float3.zero;
            float3 st = float3.zero;

            for (int i = 0; i < nHs; i++)
            {
                float3 pt = hsP[i];
                float along = math.dot(pt - p0, xHat);
                int k = (int)((along - xMin) * invDx);
                if (k < 0) k = 0;
                else if (k > lastStrip) k = lastStrip;

                HydroStripSummary sk = strips[k];
                float wake = 0f;
                if (sk.WakeDepth >= 0f)
                {
                    float depth = originDepth - math.dot(pt - hdOrigin, up);
                    wake = depth <= sk.WakeDepth ? 1f : sk.WakeDepth / depth;
                }
                else if (sk.Separated != 0)
                {
                    wake = 1f;
                }

                double secK = sk.Sec;
                float w = (float)((1.0 - take * secK) * (1.0 - vented * secK * wake));
                if (stepSuction > 0.0 && (sk.WakeDepth >= 0f || sk.Separated != 0) && hsPr[i] > 0f)
                    w *= (float)(1.0 - math.min(1.0, stepSuction * secK / hsPr[i]));

                float3 fi = hsF[i] * w;
                float3 ti = hsT[i] * w;

                if (transomOn && sk.RunEnd >= 0 && sk.TransomScale > 0f)
                {
                    double d = along - (xMin + sk.RunEnd * dx);
                    double kept = math.tanh(math.max(0.0, d) * invTransomLen);
                    float lost = (float)((1.0 - kept) * sk.TransomScale);
                    if (lost > 0f)
                    {
                        float3 uVec = up * (math.dot(fi, up) * lost);
                        fi -= uVec;
                        ti -= math.cross(pt - hsCom, uVec);
                    }
                }

                sf += fi;
                st += ti;
            }

            *outForce = sf;
            *outTorque = st;
        }
    }
}
