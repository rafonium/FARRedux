using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace FerramAerospaceResearch.Geometry.Voxel
{
    /// <summary>
    /// Byte-sized bitflags matching FerramAerospaceResearch.FARPartGeometry.VoxelOrientationPlane.
    /// </summary>
    public static class VoxelPlane
    {
        public const byte None = 0;
        public const byte XUp = 1;
        public const byte XDown = 2;
        public const byte YUp = 4;
        public const byte YDown = 8;
        public const byte ZUp = 16;
        public const byte ZDown = 32;
        public const byte FillVoxel = 64;
    }

    /// <summary>
    /// Blittable part ownership priority rank used during deterministic multi-threaded voxelization.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct VoxelOwnerRankData
    {
        public static readonly VoxelOwnerRankData None = new VoxelOwnerRankData(int.MinValue, int.MaxValue, false);

        public int Priority;
        public int Order;
        public byte Wing; // 0 = false, 1 = true (blittable for Burst)

        public bool IsWing => Wing != 0;

        public VoxelOwnerRankData(int priority, int order, bool wing = false)
        {
            Priority = priority;
            Order = order;
            Wing = wing ? (byte)1 : (byte)0;
        }
    }

    /// <summary>
    /// Flat 12-byte unmanaged value-type replacement for heap-allocated PartSizePair8Bit / PartSizePair4Bit objects.
    /// Contains zero managed references so Boehm GC performs zero pointer scanning across voxel chunk pools.
    /// </summary>
    [StructLayout(LayoutKind.Sequential, Pack = 1)]
    public struct VoxelCell
    {
        private const float AreaScaling8Bit = 1f / (255f * 255f * 255f);
        private const float AreaScaling4Bit = 1f / (15f * 15f * 15f);

        /// <summary>0 = empty/no part; 1..65535 indexes into VehicleVoxel's part table.</summary>
        public ushort PartIndex;

        /// <summary>0 = none; 1..65535 indexes into VehicleVoxel's part table for shared wing claims.</summary>
        public ushort WingIndex;

        public byte OwnerLocation;
        public byte WingLocation;

        public byte XPlaneUp;
        public byte XPlaneDown;
        public byte YPlaneUp;
        public byte YPlaneDown;
        public byte ZPlaneUp;
        public byte ZPlaneDown;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool HasVolume()
        {
            return (XPlaneUp | XPlaneDown | YPlaneUp | YPlaneDown | ZPlaneUp | ZPlaneDown) != 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public float GetSize(bool highRes)
        {
            return highRes ? GetSize8Bit() : GetSize4Bit();
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public float GetSize8Bit()
        {
            int x = XPlaneUp + XPlaneDown;
            int y = YPlaneUp + YPlaneDown;
            int z = ZPlaneUp + ZPlaneDown;

            if (x > 255)
                x -= 255;
            if (z > 255)
                z -= 255;

            if (x == 0)
            {
                if (y == 0 && z == 0)
                    return 0f;
                x = 255;
            }

            if (z == 0)
                z = 255;

            float size = x * 255 * z;
            return size * AreaScaling8Bit;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public float GetSize4Bit()
        {
            int x = XPlaneUp + XPlaneDown;
            int y = YPlaneUp + YPlaneDown;
            int z = ZPlaneUp + ZPlaneDown;

            if (x > 15)
                x -= 15;
            if (z > 15)
                z -= 15;

            if (x == 0)
            {
                if (y == 0 && z == 0)
                    return 0f;
                x = 15;
            }

            if (z == 0)
                z = 15;

            float size = x * 15 * z;
            return size * AreaScaling4Bit;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void SetFilledSides(byte filledPlanes, byte maxLoc)
        {
            if ((filledPlanes & VoxelPlane.XUp) != 0) XPlaneUp = maxLoc;
            if ((filledPlanes & VoxelPlane.XDown) != 0) XPlaneDown = maxLoc;
            if ((filledPlanes & VoxelPlane.YUp) != 0) YPlaneUp = maxLoc;
            if ((filledPlanes & VoxelPlane.YDown) != 0) YPlaneDown = maxLoc;
            if ((filledPlanes & VoxelPlane.ZUp) != 0) ZPlaneUp = maxLoc;
            if ((filledPlanes & VoxelPlane.ZDown) != 0) ZPlaneDown = maxLoc;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void SetPlaneLocation(byte plane, byte location)
        {
            switch (plane)
            {
                case VoxelPlane.XUp:
                    if (location > XPlaneUp) XPlaneUp = location;
                    break;
                case VoxelPlane.XDown:
                    if (location > XPlaneDown) XPlaneDown = location;
                    break;
                case VoxelPlane.YUp:
                    if (location > YPlaneUp) YPlaneUp = location;
                    break;
                case VoxelPlane.YDown:
                    if (location > YPlaneDown) YPlaneDown = location;
                    break;
                case VoxelPlane.ZUp:
                    if (location > ZPlaneUp) ZPlaneUp = location;
                    break;
                case VoxelPlane.ZDown:
                    if (location > ZPlaneDown) ZPlaneDown = location;
                    break;
                case VoxelPlane.FillVoxel:
                    if (location > XPlaneUp) XPlaneUp = location;
                    if (location > XPlaneDown) XPlaneDown = location;
                    if (location > YPlaneUp) YPlaneUp = location;
                    if (location > YPlaneDown) YPlaneDown = location;
                    if (location > ZPlaneUp) ZPlaneUp = location;
                    if (location > ZPlaneDown) ZPlaneDown = location;
                    break;
            }
        }
    }

    /// <summary>
    /// Compact 8-byte voxel hit emitted by Burst triangle rasterization kernels before chunk merge.
    /// </summary>
    [StructLayout(LayoutKind.Sequential, Pack = 1)]
    public struct VoxelWrite
    {
        public ushort I;
        public ushort J;
        public ushort K;
        public byte Plane;
        public byte Location;
    }
}
