using System;
using FerramAerospaceResearch.FARPartGeometry;
using FerramAerospaceResearch.Geometry.Voxel;
using Unity.Mathematics;
using UnityEngine;
using Xunit;

namespace FerramAerospaceResearch.UnitTests
{
    /// <summary>
    /// Numerical and bit-equivalence tests for FAR Redux's flat VoxelCell storage and Burst geometry/voxel kernels.
    /// </summary>
    public class VoxelKernelTests
    {
        private static readonly VoxelOrientationPlane[] AllPlanes =
        {
            VoxelOrientationPlane.X_UP,
            VoxelOrientationPlane.X_DOWN,
            VoxelOrientationPlane.Y_UP,
            VoxelOrientationPlane.Y_DOWN,
            VoxelOrientationPlane.Z_UP,
            VoxelOrientationPlane.Z_DOWN,
            VoxelOrientationPlane.FILL_VOXEL
        };

        [Theory]
        [InlineData(true, 255)]
        [InlineData(false, 15)]
        public void VoxelCellMatchesLegacyPartSizePairBitForBit(bool highRes, byte maxLoc)
        {
            var rng = new System.Random(42017);
            for (int trial = 0; trial < 2500; trial++)
            {
                PartSizePair legacy = highRes ? (PartSizePair)new PartSizePair8Bit() : new PartSizePair4Bit();
                VoxelCell cell = default;

                Assert.Equal(legacy.GetSize(), cell.GetSize(highRes));

                int ops = rng.Next(1, 8);
                for (int o = 0; o < ops; o++)
                {
                    VoxelOrientationPlane p = AllPlanes[rng.Next(AllPlanes.Length)];
                    byte loc = (byte)rng.Next(0, maxLoc + 1);
                    legacy.SetPlaneLocation(p, loc);
                    cell.SetPlaneLocation((byte)p, loc);
                    Assert.Equal(legacy.GetSize(), cell.GetSize(highRes));
                    Assert.Equal(legacy.GetSize() > 0f, cell.HasVolume());
                }

                // Random filled-sides bitmask (bits 0..5)
                VoxelOrientationPlane mask = (VoxelOrientationPlane)rng.Next(0, 64);
                legacy.SetFilledSides(mask);
                cell.SetFilledSides((byte)mask, maxLoc);
                Assert.Equal(legacy.GetSize(), cell.GetSize(highRes));
            }
        }

        [SkippableFact]
        public unsafe void TransformBasisMatchesUnityMultiplyPoint3x4()
        {
            UnityRuntime.Require();
            var rng = new System.Random(1337);
            const int count = 512;
            var localVerts = new Vector3[count];
            var outVerts = new Vector3[count];
            for (int i = 0; i < count; i++)
                localVerts[i] = new Vector3(
                    (float)(rng.NextDouble() * 20 - 10),
                    (float)(rng.NextDouble() * 20 - 10),
                    (float)(rng.NextDouble() * 20 - 10));

            float4x4 fm = float4x4.TRS(
                new float3(1.5f, -3.2f, 4.7f),
                quaternion.EulerXYZ(0.47f, -1.1f, 2.46f),
                new float3(1.2f, 0.8f, 1.5f));
            Matrix4x4 m = fm;
            float3 lo, hi;
            bool hasInvalid;
            fixed (Vector3* src = localVerts)
            fixed (Vector3* dst = outVerts)
            {
                VoxelBurstKernels.TransformBasis((float3*)src, (float3*)dst, count, ref fm, out lo, out hi, out hasInvalid);
            }

            Assert.False(hasInvalid);
            Vector3 expLo = Vector3.one * float.PositiveInfinity;
            Vector3 expHi = Vector3.one * float.NegativeInfinity;
            for (int i = 0; i < count; i++)
            {
                Vector3 expected = m.MultiplyPoint3x4(localVerts[i]);
                Assert.Equal(expected.x, outVerts[i].x, 4);
                Assert.Equal(expected.y, outVerts[i].y, 4);
                Assert.Equal(expected.z, outVerts[i].z, 4);
                expLo = Vector3.Min(expLo, expected);
                expHi = Vector3.Max(expHi, expected);
            }

            Assert.Equal(expLo.x, lo.x, 4);
            Assert.Equal(expLo.y, lo.y, 4);
            Assert.Equal(expLo.z, lo.z, 4);
            Assert.Equal(expHi.x, hi.x, 4);
            Assert.Equal(expHi.y, hi.y, 4);
            Assert.Equal(expHi.z, hi.z, 4);
        }

        [SkippableFact]
        public unsafe void RasterizeMeshTrianglesHandlesAllAxesAndChunkedFlush()
        {
            UnityRuntime.Require();

            // Unit cube centered at (2, 2, 2) inside a 40x40x40 grid (element size 0.1)
            Vector3[] verts =
            {
                new Vector3(1.5f, 1.5f, 1.5f), new Vector3(2.5f, 1.5f, 1.5f),
                new Vector3(2.5f, 2.5f, 1.5f), new Vector3(1.5f, 2.5f, 1.5f),
                new Vector3(1.5f, 1.5f, 2.5f), new Vector3(2.5f, 1.5f, 2.5f),
                new Vector3(2.5f, 2.5f, 2.5f), new Vector3(1.5f, 2.5f, 2.5f)
            };
            int[] tris =
            {
                0, 2, 1, 0, 3, 2, // -Z (PerpZ)
                4, 5, 6, 4, 6, 7, // +Z (PerpZ)
                0, 1, 5, 0, 5, 4, // -Y (PerpY)
                3, 7, 6, 3, 6, 2, // +Y (PerpY)
                0, 4, 7, 0, 7, 3, // -X (PerpX)
                1, 2, 6, 1, 6, 5  // +X (PerpX)
            };

            double3 corner = new double3(0, 0, 0);
            var fullBuf = new VoxelWrite[8192];
            double areaFull = 0, axisAreaFull = 0;
            int fullCount;

            fixed (Vector3* vPtr = verts)
            fixed (int* tPtr = tris)
            fixed (VoxelWrite* wPtr = fullBuf)
            {
                int next = VoxelBurstKernels.RasterizeMeshTriangles(
                    (float3*)vPtr, tPtr, 0, tris.Length,
                    ref corner, 10.0, 40, 40, 40, 1, 255.0,
                    wPtr, fullBuf.Length, out fullCount,
                    ref areaFull, ref axisAreaFull);
                Assert.Equal(tris.Length, next);
            }

            // Surface area of 1x1x1 cube is 6, twice area is 12; axis-aligned faces have staircase factor 1.0
            Assert.Equal(12.0, areaFull, 4);
            Assert.Equal(12.0, axisAreaFull, 4);
            Assert.True(fullCount > 500);

            // Chunked flush with tiny buffer (300 writes) must produce exact same writes and areas
            var smallBuf = new VoxelWrite[300];
            var collected = new VoxelWrite[fullCount];
            int collectedCount = 0;
            double areaChunked = 0, axisAreaChunked = 0;
            int start = 0;
            fixed (Vector3* vPtr = verts)
            fixed (int* tPtr = tris)
            fixed (VoxelWrite* wPtr = smallBuf)
            {
                while (start < tris.Length)
                {
                    int next = VoxelBurstKernels.RasterizeMeshTriangles(
                        (float3*)vPtr, tPtr, start, tris.Length,
                        ref corner, 10.0, 40, 40, 40, 1, 255.0,
                        wPtr, smallBuf.Length, out int n,
                        ref areaChunked, ref axisAreaChunked);
                    Assert.True(next > start);
                    Array.Copy(smallBuf, 0, collected, collectedCount, n);
                    collectedCount += n;
                    start = next;
                }
            }

            Assert.Equal(fullCount, collectedCount);
            Assert.Equal(areaFull, areaChunked, 12);
            Assert.Equal(axisAreaFull, axisAreaChunked, 12);
            for (int i = 0; i < fullCount; i++)
            {
                Assert.Equal(fullBuf[i].I, collected[i].I);
                Assert.Equal(fullBuf[i].J, collected[i].J);
                Assert.Equal(fullBuf[i].K, collected[i].K);
                Assert.Equal(fullBuf[i].Plane, collected[i].Plane);
                Assert.Equal(fullBuf[i].Location, collected[i].Location);
            }
        }
    }
}
