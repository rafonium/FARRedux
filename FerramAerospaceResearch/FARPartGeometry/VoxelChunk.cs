/*
Ferram Aerospace Research v0.17.0.0 "Maxwell" (FAR Redux)
=========================
Aerodynamics model for Kerbal Space Program

Copyright 2022, Michael Ferrara, aka Ferram4

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   Ferram Aerospace Research is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with Ferram Aerospace Research.  If not, see <http://www.gnu.org/licenses/>.
 */

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using FerramAerospaceResearch.Geometry;
using FerramAerospaceResearch.Geometry.Voxel;
using UnityEngine;

namespace FerramAerospaceResearch.FARPartGeometry
{
    /// <summary>A part's standing in a claim on a voxel (VoxelChunk.SetPart): its priority, and its place in the vessel's part list</summary>
    internal readonly struct VoxelOwnerRank
    {
        public static readonly VoxelOwnerRank None = new VoxelOwnerRank(int.MinValue, int.MaxValue);

        public readonly int Priority;
        public readonly int Order;
        // a wing panel (a control surface too): its claim on a voxel another part owns is kept (PartSizePair.wing)
        public readonly bool Wing;

        public VoxelOwnerRank(int priority, int order, bool wing = false)
        {
            Priority = priority;
            Order = order;
            Wing = wing;
        }
    }

    /// <summary>
    /// Flat 8x8x8 voxel chunk storing 512 blittable VoxelCell structs (6 KB total, zero per-voxel GC objects or pointers).
    /// </summary>
    internal class VoxelChunk
    {
        internal const int CellCount = 512;

        internal readonly VoxelCell[] cells = new VoxelCell[CellCount];
        private Part[] partTable;
        private VoxelOwnerRankData[] partRanks;
        private Dictionary<Part, ushort> partToIndex;

        /// <summary>8-bit subvoxels (high-res) rather than 4-bit.</summary>
        public bool HighRes { get; private set; }

        private double _size;
        private Vector3d lowerCorner;
        private int offset;

        public VoxelChunk(
            double size,
            Vector3d lowerCorner,
            int iOffset,
            int jOffset,
            int kOffset,
            Part[] partTable,
            VoxelOwnerRankData[] partRanks,
            Dictionary<Part, ushort> partToIndex,
            bool usePartSize256
        )
        {
            _size = size;
            offset = iOffset + 8 * jOffset + 64 * kOffset;
            HighRes = usePartSize256;
            this.lowerCorner = lowerCorner;
            this.partTable = partTable;
            this.partRanks = partRanks;
            this.partToIndex = partToIndex;
        }

        // Legacy/benchmark compatibility overload
        public VoxelChunk(
            double size,
            Vector3d lowerCorner,
            int iOffset,
            int jOffset,
            int kOffset,
            Dictionary<Part, VoxelOwnerRank> partPriorities,
            bool usePartSize256
        )
        {
            _size = size;
            offset = iOffset + 8 * jOffset + 64 * kOffset;
            HighRes = usePartSize256;
            this.lowerCorner = lowerCorner;
            if (partPriorities != null && partPriorities.Count > 0)
            {
                int count = partPriorities.Count;
                partTable = new Part[count + 1];
                partRanks = new VoxelOwnerRankData[count + 1];
                partRanks[0] = VoxelOwnerRankData.None;
                partToIndex = new Dictionary<Part, ushort>(count, ObjectReferenceEqualityComparer<Part>.Default);
                ushort id = 1;
                foreach (KeyValuePair<Part, VoxelOwnerRank> kv in partPriorities)
                {
                    partTable[id] = kv.Key;
                    partRanks[id] = new VoxelOwnerRankData(kv.Value.Priority, kv.Value.Order, kv.Value.Wing);
                    partToIndex[kv.Key] = id;
                    id++;
                }
            }
        }

        public void SetChunk(
            double size,
            Vector3d lowerCorner,
            int iOffset,
            int jOffset,
            int kOffset,
            Part[] partTable,
            VoxelOwnerRankData[] partRanks,
            Dictionary<Part, ushort> partToIndex,
            bool usePartSize256
        )
        {
            _size = size;
            offset = iOffset + 8 * jOffset + 64 * kOffset;
            HighRes = usePartSize256;
            this.lowerCorner = lowerCorner;
            this.partTable = partTable;
            this.partRanks = partRanks;
            this.partToIndex = partToIndex;
        }

        public void ClearChunk()
        {
            offset = 0;
            lowerCorner = Vector3d.zero;
            Array.Clear(cells, 0, CellCount);
            partTable = null;
            partRanks = null;
            partToIndex = null;
        }

        // Fast O(1) no-lock write for size only (used by SolidifyLoop)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void SetVoxelPointGlobalIndexNoLock(
            int zeroBaseIndex,
            byte location,
            VoxelOrientationPlane plane = VoxelOrientationPlane.FILL_VOXEL
        )
        {
            cells[zeroBaseIndex - offset].SetPlaneLocation((byte)plane, location);
        }

        // Fast O(1) no-lock write using compact partIndex (zero Dictionary lookup)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void SetVoxelPointByPartIndexNoLock(
            int zeroBaseIndex,
            ushort partIndex,
            byte location,
            byte plane = VoxelPlane.FillVoxel
        )
        {
            SetPartByIndex(partIndex, zeroBaseIndex - offset, plane, location);
        }

        // Fast locked write using compact partIndex (zero Dictionary lookup)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void SetVoxelPointByPartIndex(
            int zeroBaseIndex,
            ushort partIndex,
            byte location,
            byte plane = VoxelPlane.FillVoxel
        )
        {
            int idx = zeroBaseIndex - offset;
            lock (cells)
            {
                SetPartByIndex(partIndex, idx, plane, location);
            }
        }

        // Batch locked write: acquires chunk lock once for a contiguous run of hits in this chunk
        public void ApplyWriteBatch(
            VoxelWrite[] writes,
            int start,
            int end,
            ushort partIndex
        )
        {
            int off = offset;
            lock (cells)
            {
                for (int w = start; w < end; w++)
                {
                    ref VoxelWrite hit = ref writes[w];
                    int idx = hit.I + 8 * hit.J + 64 * hit.K - off;
                    SetPartByIndex(partIndex, idx, hit.Plane, hit.Location);
                }
            }
        }

        // Legacy Part-based overloads (for tests / benchmarks)
        public void SetVoxelPointGlobalIndexNoLock(
            int zeroBaseIndex,
            Part p,
            byte location,
            VoxelOrientationPlane plane = VoxelOrientationPlane.FILL_VOXEL
        )
        {
            ushort partIndex = ResolvePartIndex(p);
            SetPartByIndex(partIndex, zeroBaseIndex - offset, (byte)plane, location);
        }

        public void SetVoxelPointGlobalIndex(
            int zeroBaseIndex,
            Part p,
            byte location,
            VoxelOrientationPlane plane = VoxelOrientationPlane.FILL_VOXEL
        )
        {
            ushort partIndex = ResolvePartIndex(p);
            int idx = zeroBaseIndex - offset;
            lock (cells)
            {
                SetPartByIndex(partIndex, idx, (byte)plane, location);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private ushort ResolvePartIndex(Part p)
        {
            if (p is null || partToIndex is null)
                return 0;
            return partToIndex.TryGetValue(p, out ushort id) ? id : (ushort)0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private void SetPartByIndex(ushort partIdx, int index, byte plane, byte location)
        {
            ref VoxelCell cell = ref cells[index];
            cell.SetPlaneLocation(plane, location);
            if (partIdx == 0)
                return;

            ushort ownerIdx = cell.PartIndex;
            if (ownerIdx == partIdx)
            {
                if (location > cell.OwnerLocation)
                    cell.OwnerLocation = location;
                return;
            }

            VoxelOwnerRankData[] ranks = partRanks;
            VoxelOwnerRankData rank = ranks != null && partIdx < ranks.Length ? ranks[partIdx] : VoxelOwnerRankData.None;
            VoxelOwnerRankData ownerRank = ownerIdx != 0 && ranks != null && ownerIdx < ranks.Length
                                               ? ranks[ownerIdx]
                                               : VoxelOwnerRankData.None;

            if (ownerIdx == 0 || Outranks(rank, location, ownerRank, cell.OwnerLocation))
            {
                if (ownerIdx != 0 && ownerRank.Wing != 0)
                    ClaimForWing(ref cell, ownerIdx, ownerRank, cell.OwnerLocation, ranks);
                cell.PartIndex = partIdx;
                cell.OwnerLocation = location;
            }
            else if (rank.Wing != 0)
            {
                ClaimForWing(ref cell, partIdx, rank, location, ranks);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void ClaimForWing(
            ref VoxelCell cell,
            ushort wingIdx,
            VoxelOwnerRankData rank,
            byte location,
            VoxelOwnerRankData[] ranks
        )
        {
            ushort held = cell.WingIndex;
            if (held == wingIdx)
            {
                if (location > cell.WingLocation)
                    cell.WingLocation = location;
                return;
            }

            if (held == 0 || location > cell.WingLocation)
            {
                cell.WingIndex = wingIdx;
                cell.WingLocation = location;
                return;
            }

            if (location == cell.WingLocation)
            {
                int heldOrder = ranks != null && held < ranks.Length ? ranks[held].Order : int.MaxValue;
                if (rank.Order < heldOrder)
                {
                    cell.WingIndex = wingIdx;
                    cell.WingLocation = location;
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool Outranks(VoxelOwnerRankData a, byte aLocation, VoxelOwnerRankData b, byte bLocation)
        {
            if (a.Priority != b.Priority)
                return a.Priority > b.Priority;
            if (aLocation != bLocation)
                return aLocation > bLocation;
            return a.Order < b.Order;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool VoxelPointExistsGlobalIndex(int zeroBaseIndex)
        {
            return cells[zeroBaseIndex - offset].HasVolume();
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ushort GetVoxelPartIndexGlobalIndex(int zeroBaseIndex)
        {
            return cells[zeroBaseIndex - offset].PartIndex;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Part GetVoxelPartGlobalIndex(int zeroBaseIndex)
        {
            ushort idx = cells[zeroBaseIndex - offset].PartIndex;
            return idx != 0 && partTable != null ? partTable[idx] : null;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ref VoxelCell GetVoxelCellRefGlobalIndex(int zeroBaseIndex)
        {
            return ref cells[zeroBaseIndex - offset];
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public float GetVoxelSizeGlobalIndex(int zeroBaseIndex)
        {
            return cells[zeroBaseIndex - offset].GetSize(HighRes);
        }

        /// <summary>
        /// Compatibility snapshot wrapper for reflection tests (e.g. KspTests.RealAircraftTests).
        /// Hot paths inside VehicleVoxel use GetVoxelCellRefGlobalIndex directly with zero allocations.
        /// </summary>
        public PartSizePair GetVoxelPartSizePairGlobalIndex(int zeroBaseIndex)
        {
            ref VoxelCell c = ref cells[zeroBaseIndex - offset];
            PartSizePair pair = HighRes ? (PartSizePair)new PartSizePair8Bit() : new PartSizePair4Bit();
            pair.part = c.PartIndex != 0 && partTable != null ? partTable[c.PartIndex] : null;
            pair.ownerLocation = c.OwnerLocation;
            pair.wing = c.WingIndex != 0 && partTable != null ? partTable[c.WingIndex] : null;
            pair.wingLocation = c.WingLocation;
            if (c.XPlaneUp != 0) pair.SetPlaneLocation(VoxelOrientationPlane.X_UP, c.XPlaneUp);
            if (c.XPlaneDown != 0) pair.SetPlaneLocation(VoxelOrientationPlane.X_DOWN, c.XPlaneDown);
            if (c.YPlaneUp != 0) pair.SetPlaneLocation(VoxelOrientationPlane.Y_UP, c.YPlaneUp);
            if (c.YPlaneDown != 0) pair.SetPlaneLocation(VoxelOrientationPlane.Y_DOWN, c.YPlaneDown);
            if (c.ZPlaneUp != 0) pair.SetPlaneLocation(VoxelOrientationPlane.Z_UP, c.ZPlaneUp);
            if (c.ZPlaneDown != 0) pair.SetPlaneLocation(VoxelOrientationPlane.Z_DOWN, c.ZPlaneDown);
            return pair;
        }

        public void VisualizeVoxels<T>(
            Matrix4x4 vesselLocalToWorldMatrix,
            PartTint tint,
            DebugVoxelMesh voxelMesh,
            T builder
        ) where T : IDebugVoxelMeshBuilder<DebugVoxel>
        {
            Part[] parts = partTable;
            bool highRes = HighRes;
            for (int i = 0; i < 8; i++)
                for (int j = 0; j < 8; j++)
                    for (int k = 0; k < 8; k++)
                    {
                        ref VoxelCell cell = ref cells[i + 8 * j + 64 * k];
                        if (cell.PartIndex == 0 || parts == null)
                            continue;
                        Part part = parts[cell.PartIndex];
                        if (part is null)
                            continue;
                        double elementSize = cell.GetSize(highRes);
                        if (elementSize > 1)
                            elementSize = 1;

                        elementSize *= _size * 0.5f;
                        var vx =
                            new DebugVoxel(vesselLocalToWorldMatrix.MultiplyPoint3x4(lowerCorner +
                                               new Vector3d(i, j, k) * _size),
                                           (float)elementSize,
                                           tint.GetOrAdd(part));
                        voxelMesh.Add(builder, vx);
                    }
        }
    }

    public enum VoxelOrientationPlane
    {
        NONE = 0,
        X_UP = 1,
        X_DOWN = 2,
        Y_UP = 4,
        Y_DOWN = 8,
        Z_UP = 16,
        Z_DOWN = 32,
        FILL_VOXEL = 64
    }
}
