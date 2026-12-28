using System;
using System.Collections.Generic;
using FerramAerospaceResearch.FARAeroComponents;
using FerramAerospaceResearch.Geometry.Hydro;
using Unity.Mathematics;
using UnityEngine;
using Xunit;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// Numerical and exactness tests for Phase 4 Burst BVH and Hydrodynamics kernels.
    /// </summary>
    public class HydroBurstKernelTests
    {
        private static void BuildClosedBox(Vector3 center, Vector3 size, out Vector3[] verts, out int[] tris)
        {
            Vector3 h = size * 0.5f;
            verts = new[]
            {
                center + new Vector3(-h.x, -h.y, -h.z), // 0
                center + new Vector3( h.x, -h.y, -h.z), // 1
                center + new Vector3( h.x,  h.y, -h.z), // 2
                center + new Vector3(-h.x,  h.y, -h.z), // 3
                center + new Vector3(-h.x, -h.y,  h.z), // 4
                center + new Vector3( h.x, -h.y,  h.z), // 5
                center + new Vector3( h.x,  h.y,  h.z), // 6
                center + new Vector3(-h.x,  h.y,  h.z), // 7
            };
            // Outward CCW winding (left-handed Unity Cross(b-a, c-a) points outward)
            tris = new[]
            {
                0, 2, 1, 0, 3, 2, // -Z
                4, 5, 6, 4, 6, 7, // +Z
                0, 1, 5, 0, 5, 4, // -Y
                3, 7, 6, 3, 6, 2, // +Y
                0, 4, 7, 0, 7, 3, // -X
                1, 2, 6, 1, 6, 5, // +X
            };
        }

        private static void BuildClosedCylinder(int rings, int segs, float radius, float height, out Vector3[] verts, out int[] tris)
        {
            var vList = new List<Vector3>();
            var tList = new List<int>();
            for (int r = 0; r <= rings; r++)
            {
                float y = -height * 0.5f + height * r / rings;
                for (int s = 0; s < segs; s++)
                {
                    float a = (float)(2.0 * Math.PI * s / segs);
                    vList.Add(new Vector3(Mathf.Cos(a) * radius, y, Mathf.Sin(a) * radius));
                }
            }
            for (int r = 0; r < rings; r++)
            {
                for (int s = 0; s < segs; s++)
                {
                    int sn = (s + 1) % segs;
                    int v00 = r * segs + s, v10 = r * segs + sn;
                    int v01 = (r + 1) * segs + s, v11 = (r + 1) * segs + sn;
                    // Outward normals in Unity left-handed cross(b-a, c-a)
                    tList.Add(v00); tList.Add(v01); tList.Add(v10);
                    tList.Add(v10); tList.Add(v01); tList.Add(v11);
                }
            }
            int botCenter = vList.Count;
            vList.Add(new Vector3(0f, -height * 0.5f, 0f));
            int topCenter = vList.Count;
            vList.Add(new Vector3(0f, height * 0.5f, 0f));
            for (int s = 0; s < segs; s++)
            {
                int sn = (s + 1) % segs;
                tList.Add(botCenter); tList.Add(s); tList.Add(sn);
                int topRing = rings * segs;
                tList.Add(topCenter); tList.Add(topRing + sn); tList.Add(topRing + s);
            }

            verts = vList.ToArray();
            tris = tList.ToArray();
        }

        [SkippableFact]
        public void BvhNearestHitAndAnyHitMatchBruteForce()
        {
            UnityRuntime.Require();
            BuildClosedCylinder(16, 16, 1.2f, 4.0f, out Vector3[] verts, out int[] tris);
            int n = tris.Length / 3;
            var ta = new Vector3[n];
            var te1 = new Vector3[n];
            var te2 = new Vector3[n];
            for (int i = 0; i < n; i++)
            {
                Vector3 a = verts[tris[3 * i]];
                ta[i] = a;
                te1[i] = verts[tris[3 * i + 1]] - a;
                te2[i] = verts[tris[3 * i + 2]] - a;
            }

            var bvh = new TriangleBvh(ta, te1, te2);
            var rng = new System.Random(4242);

            // Include axis-aligned rays (zero components -> NaN/Infinity invD slabs) and random rays
            Vector3[] fixedDirs =
            {
                Vector3.right, Vector3.left, Vector3.up, Vector3.down, Vector3.forward, Vector3.back
            };

            for (int r = 0; r < 600; r++)
            {
                Vector3 o = new Vector3((float)(rng.NextDouble() * 6 - 3),
                                        (float)(rng.NextDouble() * 6 - 3),
                                        (float)(rng.NextDouble() * 6 - 3));
                Vector3 d = r < fixedDirs.Length
                                ? fixedDirs[r]
                                : new Vector3((float)(rng.NextDouble() * 2 - 1),
                                              (float)(rng.NextDouble() * 2 - 1),
                                              (float)(rng.NextDouble() * 2 - 1)).normalized;
                int skip = r % 5 == 0 ? rng.Next(0, n) : -1;
                float tMax = r % 3 == 0 ? (float)(0.5 + rng.NextDouble() * 4.0) : float.PositiveInfinity;

                float bruteBest = float.PositiveInfinity;
                bool bruteAny = false;
                for (int i = 0; i < n; i++)
                {
                    if (i == skip)
                        continue;
                    if (TriangleBvh.Ray(o, d, ta[i], te1[i], te2[i], out float t) && t > 1e-4f)
                    {
                        if (t < bruteBest)
                            bruteBest = t;
                        if (t < tMax)
                            bruteAny = true;
                    }
                }

                float bvhBest = bvh.NearestHit(o, d, skip);
                bool bvhAny = bvh.AnyHit(o, d, skip, tMax);

                Assert.Equal(bruteAny, bvhAny);
                if (float.IsPositiveInfinity(bruteBest))
                    Assert.True(float.IsPositiveInfinity(bvhBest));
                else
                    Assert.Equal(bruteBest, bvhBest, 4);
            }
        }

        [SkippableFact]
        public void BvhComputeContactsMatchesBruteForceInsideAndFacesAgainst()
        {
            UnityRuntime.Require();

            // Target closed mesh (other): 2x2x2 cube centered at origin
            BuildClosedBox(Vector3.zero, new Vector3(2f, 2f, 2f), out Vector3[] otherVerts, out int[] otherTris);
            int otherTriCount = otherTris.Length / 3;
            var oTa = new Vector3[otherTriCount];
            var oTe1 = new Vector3[otherTriCount];
            var oTe2 = new Vector3[otherTriCount];
            for (int i = 0; i < otherTriCount; i++)
            {
                Vector3 a = otherVerts[otherTris[3 * i]];
                oTa[i] = a;
                oTe1[i] = otherVerts[otherTris[3 * i + 1]] - a;
                oTe2[i] = otherVerts[otherTris[3 * i + 2]] - a;
            }
            var otherBvh = new TriangleBvh(oTa, oTe1, oTe2);
            var ob = new Bounds(Vector3.zero, new Vector3(2f, 2f, 2f));
            const float contactProbe = 0.02f;
            const float contactTouch = 0.02f;
            ob.Expand(2f * contactProbe);

            // Source mesh: cylinder shifted so one cap touches other's +X face and part penetrates inside,
            // plus a degenerate triangle to verify dry-list parity.
            BuildClosedCylinder(8, 12, 0.8f, 2.0f, out Vector3[] srcVerts, out int[] srcTrisBase);
            var srcTris = new int[srcTrisBase.Length + 3];
            Array.Copy(srcTrisBase, srcTris, srcTrisBase.Length);
            srcTris[srcTrisBase.Length] = 0;
            srcTris[srcTrisBase.Length + 1] = 0;
            srcTris[srcTrisBase.Length + 2] = 0; // degenerate triangle

            // Shift source so part is inside other and part touches the +X wall at x=1.0
            float4x4 fm = float4x4.TRS(new float3(0.6f, 0.1f, -0.05f), quaternion.EulerXYZ(0.15f, -0.25f, 0.4f), new float3(1f));
            Matrix4x4 toOther = fm;

            // Brute-force reference matching original PartHydrodynamics.ContactsWith
            var expContacts = new List<int>();
            var expDry = new List<int>();
            int srcTriCount = srcTris.Length / 3;
            Vector3 insideDir = new Vector3(0.3713907f, 0.5570860f, 0.7427813f);
            Vector3 obMin = ob.min, obMax = ob.max;
            for (int f = 0; f < srcTriCount; f++)
            {
                Vector3 a = srcVerts[srcTris[3 * f]], b = srcVerts[srcTris[3 * f + 1]], cc = srcVerts[srcTris[3 * f + 2]];
                Vector3 n = Vector3.Cross(b - a, cc - a);
                if (n.sqrMagnitude < 1e-12f)
                {
                    expDry.Add(f);
                    continue;
                }
                Vector3 mid = (a + b + cc) / 3f;
                Vector3 q = toOther.MultiplyPoint3x4(mid + n.normalized * contactProbe);
                if (q.x < obMin.x || q.x > obMax.x || q.y < obMin.y || q.y > obMax.y || q.z < obMin.z || q.z > obMax.z)
                    continue;
                int crossings = 0;
                for (int j = 0; j < otherTriCount; j++)
                    if (TriangleBvh.Ray(q, insideDir, oTa[j], oTe1[j], oTe2[j], out float d) && d > 0f)
                        crossings++;
                if ((crossings & 1) == 0)
                    continue;
                expContacts.Add(f);

                Vector3 midOther = toOther.MultiplyPoint3x4(mid);
                Vector3 nOther = toOther.MultiplyVector(n).normalized;
                bool against = false;
                for (int j = 0; j < otherTriCount; j++)
                {
                    Vector3 fn = Vector3.Cross(oTe1[j], oTe2[j]);
                    if (Vector3.Dot(fn, nOther) > -0.5f * fn.magnitude)
                        continue;
                    if (TriangleBvh.Ray(midOther, nOther, oTa[j], oTe1[j], oTe2[j], out float d) && Math.Abs(d) < contactTouch)
                    {
                        against = true;
                        break;
                    }
                }
                if (!against)
                    expDry.Add(f);
            }

            var actContactsBuf = new int[srcTriCount];
            var actDryBuf = new int[srcTriCount];
            otherBvh.ComputeContacts(srcVerts, srcTris, srcTriCount, toOther, ob, contactProbe, contactTouch,
                                     actContactsBuf, out int cCount, actDryBuf, out int dCount);

            Assert.True(expContacts.Count > 10, "Test geometry should produce nontrivial contacts.");
            Assert.Equal(expContacts.Count, cCount);
            Assert.Equal(expDry.Count, dCount);
            for (int i = 0; i < cCount; i++)
                Assert.Equal(expContacts[i], actContactsBuf[i]);
            for (int i = 0; i < dCount; i++)
                Assert.Equal(expDry[i], actDryBuf[i]);
        }

        [SkippableFact]
        public unsafe void GatherTransformAndClipMatchesArchimedesBuoyancyAndRim()
        {
            UnityRuntime.Require();

            // 1m x 1m x 1m closed cube centered at origin, rho*g = 10000 N/m^3 -> full buoyancy = 10,000 N upward (+Y)
            BuildClosedBox(Vector3.zero, new Vector3(1f, 1f, 1f), out Vector3[] localVerts, out int[] tris);
            int triCount = tris.Length / 3;
            var worldVerts = new Vector3[localVerts.Length];
            var depths = new float[localVerts.Length];
            float4x4 l2w = float4x4.identity;
            float3 p0 = float3.zero;
            float3 up = new float3(0f, 1f, 0f);
            const float scale = 10000f;

            var hsF = new Vector3[triCount * 2];
            var hsT = new Vector3[triCount * 2];
            var hsP = new Vector3[triCount * 2];
            var hsPr = new float[triCount * 2];
            var polyVerts = new Vector3[triCount * 4];
            var polyCounts = new int[triCount];
            var polyNormals = new Vector3[triCount];
            var polyTris = new int[triCount];
            var rimVerts = new Vector3[triCount * 5];
            var rimCounts = new int[triCount];

            // Case 1: Half-submerged (depth0 = 0.0 -> y in [-0.5, 0] underwater, volume = 0.5 m^3 -> F = +5000 N Y)
            // Case 2: Fully submerged (depth0 = 3.0 -> volume = 1.0 m^3 -> F = +10000 N Y)
            (double depth0, float expectedFy, float rimBand, bool expectRim)[] cases =
            {
                (0.0, 5000f, 0.25f, false),
                (3.0, 10000f, 0f, false),
                (-0.4, 1000f, 0.45f, false)
            };

            foreach (var c in cases)
            {
                fixed (Vector3* lvPtr = localVerts)
                fixed (Vector3* wvPtr = worldVerts)
                fixed (float* dPtr = depths)
                fixed (int* tPtr = tris)
                fixed (Vector3* hsFPtr = hsF)
                fixed (Vector3* hsTPtr = hsT)
                fixed (Vector3* hsPPtr = hsP)
                fixed (float* hsPrPtr = hsPr)
                fixed (Vector3* pvPtr = polyVerts)
                fixed (int* pcPtr = polyCounts)
                fixed (Vector3* pnPtr = polyNormals)
                fixed (int* ptPtr = polyTris)
                fixed (Vector3* rvPtr = rimVerts)
                fixed (int* rcPtr = rimCounts)
                {
                    HydroBurstKernels.TransformAndComputeDepths(
                        (float3*)lvPtr, (float3*)wvPtr, dPtr, localVerts.Length,
                        ref l2w, p0, up, c.depth0,
                        out float top, out float bottom, out bool anyWet);
                    Assert.True(anyWet);
                    Assert.Equal((float)(c.depth0 - 0.5), top, 4);
                    Assert.Equal((float)(c.depth0 + 0.5), bottom, 4);

                    HydroGatherOut gOut = default;
                    HydroBurstKernels.ClipAndIntegrateHydrostatics(
                        (float3*)wvPtr, dPtr, tPtr, triCount, triCount,
                        float3.zero, up, scale, c.rimBand, 0.1f,
                        true, false, false, 1,
                        null, null, null,
                        (float3*)hsFPtr, (float3*)hsTPtr, (float3*)hsPPtr, hsPrPtr, 0,
                        (float3*)pvPtr, pcPtr, (float3*)pnPtr, ptPtr,
                        c.rimBand > 0f ? (float3*)rvPtr : null,
                        c.rimBand > 0f ? rcPtr : null,
                        ref gOut);

                    Assert.Equal(0f, gOut.HsForceSum.x, 2);
                    Assert.Equal(c.expectedFy, gOut.HsForceSum.y, 1);
                    Assert.Equal(0f, gOut.HsForceSum.z, 2);
                    Assert.Equal(0f, gOut.HsTorqueSum.x, 2);
                    Assert.Equal(0f, gOut.HsTorqueSum.y, 2);
                    Assert.Equal(0f, gOut.HsTorqueSum.z, 2);
                    Assert.True(gOut.PolyCount > 0);
                    Assert.True(gOut.HsCount > 0);
                    if (c.expectRim)
                        Assert.True(gOut.RimCount > 0);
                }
            }
        }

        [SkippableFact]
        public unsafe void SumHydrostaticFansMatchesManagedTanhPass()
        {
            UnityRuntime.Require();
            var rng = new System.Random(7711);
            const int nHs = 256;
            const int nStrips = 24;

            var hsF = new Vector3[nHs];
            var hsT = new Vector3[nHs];
            var hsP = new Vector3[nHs];
            var hsPr = new float[nHs];
            for (int i = 0; i < nHs; i++)
            {
                hsF[i] = new Vector3((float)(rng.NextDouble() * 400 - 200), (float)(rng.NextDouble() * 1500), (float)(rng.NextDouble() * 400 - 200));
                hsT[i] = new Vector3((float)(rng.NextDouble() * 200 - 100), (float)(rng.NextDouble() * 200 - 100), (float)(rng.NextDouble() * 200 - 100));
                hsP[i] = new Vector3((float)(rng.NextDouble() * 12 - 2), (float)(rng.NextDouble() * 2 - 2), (float)(rng.NextDouble() * 3 - 1.5));
                hsPr[i] = (float)(1000 + rng.NextDouble() * 15000);
            }

            var summaries = new HydroStripSummary[nStrips];
            for (int k = 0; k < nStrips; k++)
            {
                summaries[k] = new HydroStripSummary
                {
                    Sec = (float)(0.2 + 0.8 * (k / (double)(nStrips - 1))),
                    WakeDepth = k % 4 == 0 ? 0.45f : -1f,
                    TransomScale = k % 3 == 0 ? 0.65f : 0f,
                    RunEnd = k % 3 == 0 ? Math.Max(0, k - 2) : -1,
                    Separated = (k % 5 == 0) ? (byte)1 : (byte)0
                };
            }

            Vector3 p0 = new Vector3(1f, 0.5f, -0.5f);
            Vector3 xHat = new Vector3(0.8f, 0f, 0.6f).normalized;
            Vector3 up = Vector3.up;
            Vector3 hdOrigin = new Vector3(0.2f, 0.1f, -0.2f);
            Vector3 hsCom = new Vector3(2.5f, -0.3f, 0.1f);
            float originDepth = 1.2f, xMin = -3f, dx = 0.5f;
            double take = 0.35, vented = 0.6, stepSuction = 450.0, transomLen = 2.4;

            // Managed reference
            float sfx = 0, sfy = 0, sfz = 0, stx = 0, sty = 0, stz = 0;
            for (int i = 0; i < nHs; i++)
            {
                Vector3 pt = hsP[i];
                float along = Vector3.Dot(pt - p0, xHat);
                int k = Mathf.Clamp((int)((along - xMin) / dx), 0, nStrips - 1);
                HydroStripSummary sk = summaries[k];
                float wake = 0f;
                if (sk.WakeDepth >= 0f)
                {
                    float depth = originDepth - Vector3.Dot(pt - hdOrigin, up);
                    wake = depth <= sk.WakeDepth ? 1f : sk.WakeDepth / depth;
                }
                else if (sk.Separated != 0)
                    wake = 1f;

                float w = (float)((1.0 - take * sk.Sec) * (1.0 - vented * sk.Sec * wake));
                if (stepSuction > 0 && (sk.WakeDepth >= 0f || sk.Separated != 0) && hsPr[i] > 0f)
                    w *= (float)(1.0 - Math.Min(1.0, stepSuction * sk.Sec / hsPr[i]));

                Vector3 fi = hsF[i] * w;
                Vector3 ti = hsT[i] * w;
                if (sk.RunEnd >= 0 && sk.TransomScale > 0f)
                {
                    double d = along - (xMin + sk.RunEnd * dx);
                    double kept = Math.Tanh(Math.Max(0.0, d) / transomLen);
                    float lost = (float)((1.0 - kept) * sk.TransomScale);
                    if (lost > 0f)
                    {
                        Vector3 uVec = up * (Vector3.Dot(fi, up) * lost);
                        fi -= uVec;
                        ti -= Vector3.Cross(pt - hsCom, uVec);
                    }
                }
                sfx += fi.x; sfy += fi.y; sfz += fi.z;
                stx += ti.x; sty += ti.y; stz += ti.z;
            }

            float3 actF, actT;
            fixed (Vector3* fPtr = hsF)
            fixed (Vector3* tPtr = hsT)
            fixed (Vector3* pPtr = hsP)
            fixed (float* prPtr = hsPr)
            fixed (HydroStripSummary* sPtr = summaries)
            {
                HydroBurstKernels.SumHydrostaticFans(
                    (float3*)fPtr, (float3*)tPtr, (float3*)pPtr, prPtr, nHs,
                    sPtr, nStrips,
                    new float3(p0.x, p0.y, p0.z), new float3(xHat.x, xHat.y, xHat.z), new float3(up.x, up.y, up.z),
                    new float3(hdOrigin.x, hdOrigin.y, hdOrigin.z), new float3(hsCom.x, hsCom.y, hsCom.z),
                    originDepth, xMin, dx, take, vented, stepSuction, true, 1.0 / transomLen,
                    out actF, out actT);
            }

            Vector3 expF = new Vector3(sfx, sfy, sfz);
            Vector3 expT = new Vector3(stx, sty, stz);
            Assert.True((expF - new Vector3(actF.x, actF.y, actF.z)).magnitude <= 1e-4f * Math.Max(1f, expF.magnitude));
            Assert.True((expT - new Vector3(actT.x, actT.y, actT.z)).magnitude <= 1e-4f * Math.Max(1f, expT.magnitude));
        }
    }
}
