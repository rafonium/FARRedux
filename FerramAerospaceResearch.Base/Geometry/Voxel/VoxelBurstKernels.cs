using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using AOT;
using Unity.Burst;
using Unity.Mathematics;

namespace FerramAerospaceResearch.Geometry.Voxel
{
    /// <summary>
    /// Burst-compiled unmanaged geometry & voxel rasterization kernels callable from both main and worker threads.
    /// Automatically uses KSPBurst LLVM-12 native code when running in KSP, with a transparent identical C# fallback
    /// outside Unity (e.g. offline .NET Framework unit tests).
    /// </summary>
    [BurstCompile]
    public static unsafe class VoxelBurstKernels
    {
        private const double RC = 0.5;
        private const float RC_SQ = 0.25f;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate void TransformBasisDelegate(
            float3* localVerts,
            float3* outVerts,
            int count,
            float4x4* matrix,
            float3* outLow,
            float3* outHigh,
            int* outHasInvalid);

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate int RasterizeMeshDelegate(
            float3* verts,
            int* tris,
            int triIndexStart,
            int triIndexEnd,
            double3* localLowerCorner,
            double invElementSize,
            int xCellLength,
            int yCellLength,
            int zCellLength,
            int invertXYZ,
            double maxLocation,
            VoxelWrite* outWrites,
            int maxWrites,
            int* outWriteCount,
            double* outArea,
            double* outAxisArea);

        private static bool initialized;
        private static readonly object initLock = new object();
        private static FunctionPointer<TransformBasisDelegate> transformBasisFn;
        private static FunctionPointer<RasterizeMeshDelegate> rasterizeMeshFn;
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
                        transformBasisFn = BurstCompiler.CompileFunctionPointer<TransformBasisDelegate>(TransformBasisImpl);
                        rasterizeMeshFn = BurstCompiler.CompileFunctionPointer<RasterizeMeshDelegate>(RasterizeMeshImpl);
                        burstActive = transformBasisFn.IsCreated && rasterizeMeshFn.IsCreated;
                    }
                }
                catch
                {
                    // Offline unit tests / Burst disabled: gracefully run managed identical implementation.
                    burstActive = false;
                }

                initialized = true;
            }
        }

        public static void TransformBasis(
            float3* localVerts,
            float3* outVerts,
            int count,
            ref float4x4 matrix,
            out float3 low,
            out float3 high,
            out bool hasInvalid)
        {
            EnsureInitialized();
            float3 lo = new float3(float.PositiveInfinity);
            float3 hi = new float3(float.NegativeInfinity);
            int invalid = 0;

            fixed (float4x4* matPtr = &matrix)
            {
                if (burstActive)
                    transformBasisFn.Invoke(localVerts, outVerts, count, matPtr, &lo, &hi, &invalid);
                else
                    TransformBasisImpl(localVerts, outVerts, count, matPtr, &lo, &hi, &invalid);
            }

            low = lo;
            high = hi;
            hasInvalid = invalid != 0;
        }

        /// <summary>
        /// Rasterizes triangles in [triIndexStart, triIndexEnd) (stride 3) into outWrites.
        /// Returns the next triangle index to resume from (== triIndexEnd when finished), allowing chunked flushing
        /// into a fixed reusable per-thread buffer without ever allocating.
        /// </summary>
        public static int RasterizeMeshTriangles(
            float3* verts,
            int* tris,
            int triIndexStart,
            int triIndexEnd,
            ref double3 localLowerCorner,
            double invElementSize,
            int xCellLength,
            int yCellLength,
            int zCellLength,
            int invertXYZ,
            double maxLocation,
            VoxelWrite* outWrites,
            int maxWrites,
            out int writeCount,
            ref double area,
            ref double axisArea)
        {
            EnsureInitialized();
            int count = 0;
            double a = area;
            double aa = axisArea;
            int nextTri;

            fixed (double3* cornerPtr = &localLowerCorner)
            {
                if (burstActive)
                {
                    nextTri = rasterizeMeshFn.Invoke(
                        verts, tris, triIndexStart, triIndexEnd, cornerPtr, invElementSize,
                        xCellLength, yCellLength, zCellLength, invertXYZ, maxLocation,
                        outWrites, maxWrites, &count, &a, &aa);
                }
                else
                {
                    nextTri = RasterizeMeshImpl(
                        verts, tris, triIndexStart, triIndexEnd, cornerPtr, invElementSize,
                        xCellLength, yCellLength, zCellLength, invertXYZ, maxLocation,
                        outWrites, maxWrites, &count, &a, &aa);
                }
            }

            writeCount = count;
            area = a;
            axisArea = aa;
            return nextTri;
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(TransformBasisDelegate))]
        private static void TransformBasisImpl(
            float3* localVerts,
            float3* outVerts,
            int count,
            float4x4* matrix,
            float3* outLow,
            float3* outHigh,
            int* outHasInvalid)
        {
            float4x4 m = *matrix;
            float3 low = new float3(float.PositiveInfinity);
            float3 high = new float3(float.NegativeInfinity);
            int invalid = 0;

            float3 c0 = m.c0.xyz;
            float3 c1 = m.c1.xyz;
            float3 c2 = m.c2.xyz;
            float3 c3 = m.c3.xyz;

            for (int i = 0; i < count; i++)
            {
                float3 v = localVerts[i];
                float3 vert = c0 * v.x + c1 * v.y + c2 * v.z + c3;
                float sum = vert.x + vert.y + vert.z;
                if (math.isnan(sum) || math.isinf(sum))
                    invalid = 1;
                outVerts[i] = vert;
                low = math.min(low, vert);
                high = math.max(high, vert);
            }

            *outLow = low;
            *outHigh = high;
            *outHasInvalid = invalid;
        }

        [BurstCompile]
        [MonoPInvokeCallback(typeof(RasterizeMeshDelegate))]
        private static int RasterizeMeshImpl(
            float3* verts,
            int* tris,
            int triIndexStart,
            int triIndexEnd,
            double3* localLowerCornerPtr,
            double invElementSize,
            int xCellLength,
            int yCellLength,
            int zCellLength,
            int invertXYZ,
            double maxLocation,
            VoxelWrite* outWrites,
            int maxWrites,
            int* outWriteCount,
            double* outArea,
            double* outAxisArea)
        {
            double3 lowerCorner = *localLowerCornerPtr;
            int writeCount = 0;
            double area = *outArea;
            double axisArea = *outAxisArea;

            // Leave headroom before the end of the buffer; if a single huge triangle exceeds the remaining buffer,
            // we check writeCount < maxWrites on each write and break safely if full before starting the next triangle.
            int a = triIndexStart;
            for (; a < triIndexEnd; a += 3)
            {
                float3 v1 = verts[tris[a]];
                float3 v2 = verts[tris[a + 1]];
                float3 v3 = verts[tris[a + 2]];

                // Compute index-space plane equation (matches VehicleVoxel.CalculateEquationOfPlaneInIndices)
                double3 d1 = new double3(v1.x, v1.y, v1.z);
                double3 d2 = new double3(v2.x, v2.y, v2.z);
                double3 d3 = new double3(v3.x, v3.y, v3.z);
                double3 e12d = d2 - d1;
                double3 e13d = d3 - d1;
                double3 crossD = math.cross(e12d, e13d);
                double wD = (crossD.x * (lowerCorner.x - d1.x) +
                             crossD.y * (lowerCorner.y - d1.y) +
                             crossD.z * (lowerCorner.z - d1.z)) * invElementSize;

                // Match Unity Vector4 float precision of indexPlane in upstream FAR
                float4 indexPlane = new float4((float)crossD.x, (float)crossD.y, (float)crossD.z, (float)wD);

                double ax = math.abs((double)indexPlane.x);
                double ay = math.abs((double)indexPlane.y);
                double az = math.abs((double)indexPlane.z);
                double testSum = ax + ay + az;

                bool overflow = false;
                if (!(testSum == 0.0 || math.isnan(testSum) || math.isinf(testSum)))
                {
                    float3 vp1 = new float3((float)((d1.x - lowerCorner.x) * invElementSize),
                                            (float)((d1.y - lowerCorner.y) * invElementSize),
                                            (float)((d1.z - lowerCorner.z) * invElementSize));
                    float3 vp2 = new float3((float)((d2.x - lowerCorner.x) * invElementSize),
                                            (float)((d2.y - lowerCorner.y) * invElementSize),
                                            (float)((d2.z - lowerCorner.z) * invElementSize));
                    float3 vp3 = new float3((float)((d3.x - lowerCorner.x) * invElementSize),
                                            (float)((d3.y - lowerCorner.y) * invElementSize),
                                            (float)((d3.z - lowerCorner.z) * invElementSize));

                    int startCount = writeCount;
                    if (az >= ay && az >= ax * 0.999)
                    {
                        overflow = !RasterizePerpZ(indexPlane, vp1, vp2, vp3, invertXYZ, maxLocation,
                                                   xCellLength, yCellLength, zCellLength,
                                                   outWrites, maxWrites, ref writeCount);
                    }
                    else if (ax > az && ax >= ay)
                    {
                        overflow = !RasterizePerpX(indexPlane, vp1, vp2, vp3, invertXYZ, maxLocation,
                                                   xCellLength, yCellLength, zCellLength,
                                                   outWrites, maxWrites, ref writeCount);
                    }
                    else
                    {
                        overflow = !RasterizePerpY(indexPlane, vp1, vp2, vp3, invertXYZ, maxLocation,
                                                   xCellLength, yCellLength, zCellLength,
                                                   outWrites, maxWrites, ref writeCount);
                    }

                    if (overflow)
                    {
                        // Rewind partial writes from this triangle if buffer wasn't empty at start;
                        // caller flushes and re-invokes starting from triangle `a`.
                        if (startCount > 0)
                        {
                            writeCount = startCount;
                            break;
                        }
                        // Pathological single triangle larger than maxWrites: keep what fit and advance.
                    }
                }

                // Twice the triangle's area as a vector along its normal (matches UpdateFromMesh)
                float3 n = math.cross(v2 - v1, v3 - v1);
                area += math.length(n);
                axisArea += math.abs(n.x) + math.abs(n.y) + math.abs(n.z);
            }

            *outWriteCount = writeCount;
            *outArea = area;
            *outAxisArea = axisArea;
            return a;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static int SignFloat(float v)
        {
            return v > 0f ? 1 : v < 0f ? -1 : 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static double DistanceFromSide(float3 sideVector, float sideSqMag, float3 testVec)
        {
            float sideDot = math.dot(sideVector, testVec);
            if (sideDot < 0f || sideDot > sideSqMag)
                return 1.0;

            float3 perp = testVec - (sideDot / sideSqMag) * sideVector;
            float perpSq = math.lengthsq(perp);
            if (perpSq > RC_SQ)
                return 1.0;

            return math.sqrt(perpSq);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static byte ComputeLocation(double delta, int signW, double scale, double maxLocation)
        {
            double floatLoc = (delta * signW + 0.5) * scale;
            if (floatLoc > maxLocation) floatLoc = maxLocation;
            if (floatLoc < 0.0) floatLoc = 0.0;
            return (byte)math.ceil(floatLoc);
        }

        private static bool RasterizePerpX(
            float4 indexPlane,
            float3 vert1Proj,
            float3 vert2Proj,
            float3 vert3Proj,
            int invertTri,
            double maxLocation,
            int xCellLength,
            int yCellLength,
            int zCellLength,
            VoxelWrite* outWrites,
            int maxWrites,
            ref int writeCount)
        {
            float3 p1p2 = vert2Proj - vert1Proj;
            float3 p1p3 = vert3Proj - vert1Proj;
            float3 p2p3 = vert3Proj - vert2Proj;
            float sq12 = math.lengthsq(p1p2);
            float sq13 = math.lengthsq(p1p3);
            float sq23 = math.lengthsq(p2p3);

            int signW = -SignFloat(math.cross(p1p2, p1p3).x) * invertTri;
            byte plane = signW <= 0 ? VoxelPlane.XUp : VoxelPlane.XDown;

            double dot12_12 = (double)p1p2.z * p1p2.z + (double)p1p2.y * p1p2.y;
            double dot12_13 = (double)p1p2.z * p1p3.z + (double)p1p2.y * p1p3.y;
            double dot13_13 = (double)p1p3.z * p1p3.z + (double)p1p3.y * p1p3.y;
            double invDenom = 1.0 / (dot12_12 * dot13_13 - dot12_13 * dot12_13);

            int lowJ = (int)(math.min(vert1Proj.y, math.min(vert2Proj.y, vert3Proj.y)) - 1f);
            int highJ = (int)math.ceil(math.max(vert1Proj.y, math.max(vert2Proj.y, vert3Proj.y)) + 1f);
            int lowK = (int)(math.min(vert1Proj.z, math.min(vert2Proj.z, vert3Proj.z)) - 1f);
            int highK = (int)math.ceil(math.max(vert1Proj.z, math.max(vert2Proj.z, vert3Proj.z)) + 1f);

            if (lowJ < 0) lowJ = 0;
            if (lowK < 0) lowK = 0;
            if (highJ >= yCellLength) highJ = yCellLength - 1;
            if (highK >= zCellLength) highK = zCellLength - 1;

            double invIndexPlaneX = 1.0 / indexPlane.x;
            double quarterMax = maxLocation * 0.25;

            for (int j = lowJ; j <= highJ; ++j)
            {
                float dy1 = j - vert1Proj.y;
                double basePlane = (double)indexPlane.y * j + indexPlane.w;
                for (int k = lowK; k <= highK; ++k)
                {
                    float dz1 = k - vert1Proj.z;
                    double dot12_test = (double)p1p2.z * dz1 + (double)p1p2.y * dy1;
                    double dot13_test = (double)p1p3.z * dz1 + (double)p1p3.y * dy1;

                    double u = (dot13_13 * dot12_test - dot12_13 * dot13_test) * invDenom;
                    double v = (dot12_12 * dot13_test - dot12_13 * dot12_test) * invDenom;

                    double iFloat = -(basePlane + (double)indexPlane.z * k) * invIndexPlaneX;
                    int i = (int)math.round(iFloat);
                    if (i < 0 || i >= xCellLength)
                        continue;

                    byte location;
                    if (u >= 0.0 && v >= 0.0 && u + v <= 1.0)
                    {
                        location = ComputeLocation(i - iFloat, signW, maxLocation, maxLocation);
                    }
                    else
                    {
                        float3 pt = new float3(i, j, k);
                        float3 p1TestPt = pt - vert1Proj;
                        float3 p2TestPt = pt - vert2Proj;
                        float3 p3TestPt = pt - vert3Proj;
                        if (u + v < 0.5 && math.lengthsq(p1TestPt) <= RC_SQ ||
                            (u < 0.5 || u + v > 0.5) && math.lengthsq(p2TestPt) <= RC_SQ ||
                            (v < 0.5 || u + v > 0.5) && math.lengthsq(p3TestPt) <= RC_SQ)
                        {
                            location = ComputeLocation(i - iFloat, signW, quarterMax, maxLocation);
                        }
                        else
                        {
                            double distFromSide = DistanceFromSide(p1p2, sq12, p1TestPt);
                            if (distFromSide > RC)
                            {
                                distFromSide = DistanceFromSide(p1p3, sq13, p1TestPt);
                                if (distFromSide > RC)
                                {
                                    distFromSide = DistanceFromSide(p2p3, sq23, p2TestPt);
                                    if (distFromSide > RC)
                                        continue;
                                }
                            }
                            location = ComputeLocation(i - iFloat, signW, maxLocation * (RC - distFromSide), maxLocation);
                        }
                    }

                    if (writeCount >= maxWrites)
                        return false;
                    outWrites[writeCount++] = new VoxelWrite
                    {
                        I = (ushort)i,
                        J = (ushort)j,
                        K = (ushort)k,
                        Plane = plane,
                        Location = location
                    };
                }
            }

            return true;
        }

        private static bool RasterizePerpY(
            float4 indexPlane,
            float3 vert1Proj,
            float3 vert2Proj,
            float3 vert3Proj,
            int invertTri,
            double maxLocation,
            int xCellLength,
            int yCellLength,
            int zCellLength,
            VoxelWrite* outWrites,
            int maxWrites,
            ref int writeCount)
        {
            float3 p1p2 = vert2Proj - vert1Proj;
            float3 p1p3 = vert3Proj - vert1Proj;
            float3 p2p3 = vert3Proj - vert2Proj;
            float sq12 = math.lengthsq(p1p2);
            float sq13 = math.lengthsq(p1p3);
            float sq23 = math.lengthsq(p2p3);

            int signW = -SignFloat(math.cross(p1p2, p1p3).y) * invertTri;
            byte plane = signW <= 0 ? VoxelPlane.YUp : VoxelPlane.YDown;

            double dot12_12 = (double)p1p2.x * p1p2.x + (double)p1p2.z * p1p2.z;
            double dot12_13 = (double)p1p2.x * p1p3.x + (double)p1p2.z * p1p3.z;
            double dot13_13 = (double)p1p3.x * p1p3.x + (double)p1p3.z * p1p3.z;
            double invDenom = 1.0 / (dot12_12 * dot13_13 - dot12_13 * dot12_13);

            int lowI = (int)(math.min(vert1Proj.x, math.min(vert2Proj.x, vert3Proj.x)) - 1f);
            int highI = (int)math.ceil(math.max(vert1Proj.x, math.max(vert2Proj.x, vert3Proj.x)) + 1f);
            int lowK = (int)(math.min(vert1Proj.z, math.min(vert2Proj.z, vert3Proj.z)) - 1f);
            int highK = (int)math.ceil(math.max(vert1Proj.z, math.max(vert2Proj.z, vert3Proj.z)) + 1f);

            if (lowI < 0) lowI = 0;
            if (lowK < 0) lowK = 0;
            if (highI >= xCellLength) highI = xCellLength - 1;
            if (highK >= zCellLength) highK = zCellLength - 1;

            double invIndexPlaneY = 1.0 / indexPlane.y;
            double quarterMax = maxLocation * 0.25;

            for (int i = lowI; i <= highI; ++i)
            {
                float dx1 = i - vert1Proj.x;
                double basePlane = (double)indexPlane.x * i + indexPlane.w;
                for (int k = lowK; k <= highK; ++k)
                {
                    float dz1 = k - vert1Proj.z;
                    double dot12_test = (double)p1p2.x * dx1 + (double)p1p2.z * dz1;
                    double dot13_test = (double)p1p3.x * dx1 + (double)p1p3.z * dz1;

                    double u = (dot13_13 * dot12_test - dot12_13 * dot13_test) * invDenom;
                    double v = (dot12_12 * dot13_test - dot12_13 * dot12_test) * invDenom;

                    double jFloat = -(basePlane + (double)indexPlane.z * k) * invIndexPlaneY;
                    int j = (int)math.round(jFloat);
                    if (j < 0 || j >= yCellLength)
                        continue;

                    byte location;
                    if (u >= 0.0 && v >= 0.0 && u + v <= 1.0)
                    {
                        location = ComputeLocation(j - jFloat, signW, maxLocation, maxLocation);
                    }
                    else
                    {
                        float3 pt = new float3(i, j, k);
                        float3 p1TestPt = pt - vert1Proj;
                        float3 p2TestPt = pt - vert2Proj;
                        float3 p3TestPt = pt - vert3Proj;
                        if (u + v < 0.5 && math.lengthsq(p1TestPt) <= RC_SQ ||
                            (u < 0.5 || u + v > 0.5) && math.lengthsq(p2TestPt) <= RC_SQ ||
                            (v < 0.5 || u + v > 0.5) && math.lengthsq(p3TestPt) <= RC_SQ)
                        {
                            location = ComputeLocation(j - jFloat, signW, quarterMax, maxLocation);
                        }
                        else
                        {
                            double distFromSide = DistanceFromSide(p1p2, sq12, p1TestPt);
                            if (distFromSide > RC)
                            {
                                distFromSide = DistanceFromSide(p1p3, sq13, p1TestPt);
                                if (distFromSide > RC)
                                {
                                    distFromSide = DistanceFromSide(p2p3, sq23, p2TestPt);
                                    if (distFromSide > RC)
                                        continue;
                                }
                            }
                            location = ComputeLocation(j - jFloat, signW, maxLocation * (RC - distFromSide), maxLocation);
                        }
                    }

                    if (writeCount >= maxWrites)
                        return false;
                    outWrites[writeCount++] = new VoxelWrite
                    {
                        I = (ushort)i,
                        J = (ushort)j,
                        K = (ushort)k,
                        Plane = plane,
                        Location = location
                    };
                }
            }

            return true;
        }

        private static bool RasterizePerpZ(
            float4 indexPlane,
            float3 vert1Proj,
            float3 vert2Proj,
            float3 vert3Proj,
            int invertTri,
            double maxLocation,
            int xCellLength,
            int yCellLength,
            int zCellLength,
            VoxelWrite* outWrites,
            int maxWrites,
            ref int writeCount)
        {
            float3 p1p2 = vert2Proj - vert1Proj;
            float3 p1p3 = vert3Proj - vert1Proj;
            float3 p2p3 = vert3Proj - vert2Proj;
            float sq12 = math.lengthsq(p1p2);
            float sq13 = math.lengthsq(p1p3);
            float sq23 = math.lengthsq(p2p3);

            int signW = -SignFloat(math.cross(p1p2, p1p3).z) * invertTri;
            byte plane = signW <= 0 ? VoxelPlane.ZUp : VoxelPlane.ZDown;

            double dot12_12 = (double)p1p2.x * p1p2.x + (double)p1p2.y * p1p2.y;
            double dot12_13 = (double)p1p2.x * p1p3.x + (double)p1p2.y * p1p3.y;
            double dot13_13 = (double)p1p3.x * p1p3.x + (double)p1p3.y * p1p3.y;
            double invDenom = 1.0 / (dot12_12 * dot13_13 - dot12_13 * dot12_13);

            int lowI = (int)(math.min(vert1Proj.x, math.min(vert2Proj.x, vert3Proj.x)) - 1f);
            int highI = (int)math.ceil(math.max(vert1Proj.x, math.max(vert2Proj.x, vert3Proj.x)) + 1f);
            int lowJ = (int)(math.min(vert1Proj.y, math.min(vert2Proj.y, vert3Proj.y)) - 1f);
            int highJ = (int)math.ceil(math.max(vert1Proj.y, math.max(vert2Proj.y, vert3Proj.y)) + 1f);

            if (lowJ < 0) lowJ = 0;
            if (lowI < 0) lowI = 0;
            if (highJ >= yCellLength) highJ = yCellLength - 1;
            if (highI >= xCellLength) highI = xCellLength - 1;

            double invIndexPlaneZ = 1.0 / indexPlane.z;
            double quarterMax = maxLocation * 0.25;

            for (int i = lowI; i <= highI; ++i)
            {
                float dx1 = i - vert1Proj.x;
                double basePlane = (double)indexPlane.x * i + indexPlane.w;
                for (int j = lowJ; j <= highJ; ++j)
                {
                    float dy1 = j - vert1Proj.y;
                    double dot12_test = (double)p1p2.x * dx1 + (double)p1p2.y * dy1;
                    double dot13_test = (double)p1p3.x * dx1 + (double)p1p3.y * dy1;

                    double u = (dot13_13 * dot12_test - dot12_13 * dot13_test) * invDenom;
                    double v = (dot12_12 * dot13_test - dot12_13 * dot12_test) * invDenom;

                    double kFloat = -(basePlane + (double)indexPlane.y * j) * invIndexPlaneZ;
                    int k = (int)math.round(kFloat);
                    if (k < 0 || k >= zCellLength)
                        continue;

                    byte location;
                    if (u >= 0.0 && v >= 0.0 && u + v <= 1.0)
                    {
                        location = ComputeLocation(k - kFloat, signW, maxLocation, maxLocation);
                    }
                    else
                    {
                        float3 pt = new float3(i, j, k);
                        float3 p1TestPt = pt - vert1Proj;
                        float3 p2TestPt = pt - vert2Proj;
                        float3 p3TestPt = pt - vert3Proj;
                        if (u + v < 0.5 && math.lengthsq(p1TestPt) <= RC_SQ ||
                            (u < 0.5 || u + v > 0.5) && math.lengthsq(p2TestPt) <= RC_SQ ||
                            (v < 0.5 || u + v > 0.5) && math.lengthsq(p3TestPt) <= RC_SQ)
                        {
                            location = ComputeLocation(k - kFloat, signW, quarterMax, maxLocation);
                        }
                        else
                        {
                            double distFromSide = DistanceFromSide(p1p2, sq12, p1TestPt);
                            if (distFromSide > RC)
                            {
                                distFromSide = DistanceFromSide(p1p3, sq13, p1TestPt);
                                if (distFromSide > RC)
                                {
                                    distFromSide = DistanceFromSide(p2p3, sq23, p2TestPt);
                                    if (distFromSide > RC)
                                        continue;
                                }
                            }
                            location = ComputeLocation(k - kFloat, signW, maxLocation * (RC - distFromSide), maxLocation);
                        }
                    }

                    if (writeCount >= maxWrites)
                        return false;
                    outWrites[writeCount++] = new VoxelWrite
                    {
                        I = (ushort)i,
                        J = (ushort)j,
                        K = (ushort)k,
                        Plane = plane,
                        Location = location
                    };
                }
            }

            return true;
        }
    }
}
