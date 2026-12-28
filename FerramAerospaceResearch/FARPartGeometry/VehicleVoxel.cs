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

   Serious thanks:		a.g., for tons of bugfixes and code-refactorings
				stupid_chris, for the RealChuteLite implementation
            			Taverius, for correcting a ton of incorrect values
				Tetryds, for finding lots of bugs and issues and not letting me get away with them, and work on example crafts
            			sarbian, for refactoring code for working with MechJeb, and the Module Manager updates
            			ialdabaoth (who is awesome), who originally created Module Manager
                        	Regex, for adding RPM support
				DaMichel, for some ferramGraph updates and some control surface-related features
            			Duxwing, for copy editing the readme

   CompatibilityChecker by Majiir, BSD 2-clause http://opensource.org/licenses/BSD-2-Clause

   Part.cfg changes powered by sarbian & ialdabaoth's ModuleManager plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/55219

   ModularFLightIntegrator by Sarbian, Starwaster and Ferram4, MIT: http://opensource.org/licenses/MIT
	http://forum.kerbalspaceprogram.com/threads/118088

   Toolbar integration powered by blizzy78's Toolbar plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/60863
 */

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Text;
using System.Threading;
using ferram4;
using FerramAerospaceResearch.FARThreading;
using FerramAerospaceResearch.Geometry;
using FerramAerospaceResearch.Geometry.Voxel;
using KSPCommunityFixes;
using Unity.Mathematics;
using UnityEngine;

namespace FerramAerospaceResearch.FARPartGeometry
{
    public class VehicleVoxel
    {
        private const int MAX_SWEEP_PLANES_IN_QUEUE = 8;
        private const int WRITE_BUFFER_SIZE = 16384;

        private static int MAX_CHUNKS_IN_QUEUE = 4500;
        private static readonly Stack<VoxelChunk> clearedChunks = new Stack<VoxelChunk>();
        private static Stack<SweepWorkspace> clearedWorkspaces;

        private static int MAX_CHUNKS_ALLOWED;
        private static int chunksInUse;

        private static double maxLocation = 255;
        private static byte maxLocationByte = 255;
        private static bool useHigherResVoxels;

        [ThreadStatic] private static VoxelWrite[] tlsWriteBuffer;

        private readonly object _locker = new object();
        private Vessel debugVessel;
        private DebugVoxelMesh voxelMesh;

        private double invElementSize;
        private VoxelChunk[,,] voxelChunks;
        private VoxelChunk[] flatChunks;
        private Part[] partTable;
        private VoxelOwnerRankData[] partRanks;
        private Dictionary<Part, ushort> partToIndex;
        private int partCount;
        private int xLength, yLength, zLength;
        private int xCellLength, yCellLength, zCellLength;
        private int threadsQueued;
        private bool chunksRecycled;
        private bool voxelHighRes;

        private VehicleVoxel(Vessel vessel)
        {
            // Defer DebugVoxelMesh.Create (and its main-thread Unity GameObject/Mesh/Material allocation)
            // until VisualizeVoxel is actually requested.
            debugVessel = vessel;
        }

        public double ElementSize { get; private set; }

        // each part's mesh area and that area by |nx| + |ny| + |nz| of its faces' normals in the voxel axes, summed over its
        // meshes as they are voxelized: [0] the area, [1] the axis-weighted area
        private readonly Dictionary<Part, double[]> partSurfaceSums = new Dictionary<Part, double[]>();

        /// <summary>
        ///     How much a part's exposed voxel faces overstate its surface: a face of area A with unit normal n shows A (|nx| +
        ///     |ny| + |nz|) of voxel faces, its staircase (A on the grid's axes, 4/pi of it round a body of revolution along
        ///     one, up to sqrt 3). The part's mesh's area-weighted mean of that, 1 when the part has no mesh voxelized.
        /// </summary>
        public double SurfaceStaircaseFactor(Part part)
        {
            if (part is null)
                return 1;
            lock (partSurfaceSums)
            {
                if (!partSurfaceSums.TryGetValue(part, out double[] sums) || !(sums[0] > 0))
                    return 1;
                return (sums[1] / sums[0]).Clamp(1, 1.7320508075688772);
            }
        }

        public Vector3d LocalLowerRightCorner { get; private set; }
        public Bounds Bounds { get; private set; }

        public VoxelCrossSection[] EmptyCrossSectionArray
        {
            get
            {
                var array = new VoxelCrossSection[MaxArrayLength];
                for (int i = 0; i < array.Length; i++)
                    array[i].partSideAreaValues =
                        new Dictionary<Part, VoxelCrossSection.SideAreaValues>(ObjectReferenceEqualityComparer<Part>
                                                                                   .Default);
                return array;
            }
        }

        public int MaxArrayLength
        {
            get { return yCellLength + xCellLength + zCellLength; }
        }

        public double Volume { get; private set; }

        public static void VoxelSetup()
        {
            lock (clearedChunks)
            {
                useHigherResVoxels = FARSettingsScenarioModule.VoxelSettings.useHigherResVoxelPoints;
                maxLocation = useHigherResVoxels ? 255 : 15;
                maxLocationByte = (byte)maxLocation;

                if (clearedWorkspaces == null)
                {
                    clearedWorkspaces = new Stack<SweepWorkspace>(MAX_SWEEP_PLANES_IN_QUEUE);
                    for (int i = 0; i < MAX_SWEEP_PLANES_IN_QUEUE; i++)
                        clearedWorkspaces.Push(new SweepWorkspace());
                }

                // 2.2 / 64
                int chunksForQueue =
                    (int)Math.Ceiling(FARSettingsScenarioModule.VoxelSettings.numVoxelsControllableVessel * 0.034375);

                bool sameFormat = clearedChunks.Count == 0 || clearedChunks.Peek().HighRes == useHigherResVoxels;
                if (MAX_CHUNKS_IN_QUEUE == chunksForQueue && MAX_CHUNKS_ALLOWED > 0 && sameFormat)
                    return;

                if (!sameFormat)
                    clearedChunks.Clear();
                else
                    while (clearedChunks.Count > chunksForQueue)
                        clearedChunks.Pop();

                MAX_CHUNKS_IN_QUEUE = chunksForQueue;
                MAX_CHUNKS_ALLOWED = (int)Math.Ceiling(1.5 * MAX_CHUNKS_IN_QUEUE);

                ThreadSafeDebugLogger.Info("" + MAX_CHUNKS_IN_QUEUE + " " + MAX_CHUNKS_ALLOWED);
                // Allocate chunks lazily on demand in GetOrCreateChunk / ApplyWriteBatch instead of
                // eagerly pre-allocating MAX_CHUNKS_IN_QUEUE upfront; chunks are still recycled up to this cap.
                clearedChunks.TrimExcess();
            }
        }

        /// <summary>Parts whose extent moves with deployment and must not set the voxel size or place the grid (see CreateVoxel).</summary>
        private static bool SetsNoVoxelSize(Part part)
        {
            return part.Modules.Contains<ModuleWheelBase>() ||
                   part.Modules.Contains("KSPWheelBase");
        }

        public static VehicleVoxel CreateNewVoxel(
            List<GeometryPartModule> geoModules,
            int elementCount,
            bool multiThreaded = true,
            bool solidify = true,
            Vessel vessel = null
        )
        {
            var newVoxel = new VehicleVoxel(vessel);
            newVoxel.CreateVoxel(geoModules, elementCount, multiThreaded, solidify);
            return newVoxel;
        }

        private void CreateVoxel(
            List<GeometryPartModule> geoModules,
            int elementCount,
            bool multiThreaded,
            bool solidify
        )
        {
            var min = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            var max = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
            var minFixed = min;
            var maxFixed = max;

            int cap = Math.Max(geoModules.Count + 1, 16);
            var partList = new List<Part>(cap) { null }; // index 0 = empty/no part
            var rankList = new List<VoxelOwnerRankData>(cap) { VoxelOwnerRankData.None };
            partToIndex = new Dictionary<Part, ushort>(geoModules.Count, ObjectReferenceEqualityComparer<Part>.Default);

            // Determine bounds and "overriding parts" from geoModules
            for (int gmIdx = 0; gmIdx < geoModules.Count; gmIdx++)
            {
                GeometryPartModule m = geoModules[gmIdx];
                if (m is null)
                    continue;
                bool cont = true;
                while (!m.Ready)
                {
                    Thread.SpinWait(5);

                    bool test = VoxelizationThreadpool.RunInMainThread ? m.destroyed : m == null;
                    if (!test)
                        continue;
                    cont = false;
                    break;
                }

                if (!cont || !m.Valid)
                    continue;

                Vector3d minBounds = m.overallMeshBounds.min;
                Vector3d maxBounds = m.overallMeshBounds.max;

                min = Vector3d.Min(min, minBounds);
                max = Vector3d.Max(max, maxBounds);
                if (m.part is null || !SetsNoVoxelSize(m.part))
                {
                    minFixed = Vector3d.Min(minFixed, minBounds);
                    maxFixed = Vector3d.Max(maxFixed, maxBounds);
                }

                if (!(m.part is null) && !partToIndex.ContainsKey(m.part))
                {
                    int order = partList.Count - 1;
                    ushort id = (ushort)partList.Count;
                    partList.Add(m.part);
                    rankList.Add(new VoxelOwnerRankData(PartPriorityLevel(m), order,
                                                        m.part.HasModuleImplementingFast<FARWingAerodynamicModel>()));
                    partToIndex.Add(m.part, id);
                }
            }

            partTable = partList.ToArray();
            partRanks = rankList.ToArray();
            partCount = partTable.Length;
            voxelHighRes = useHigherResVoxels;

            Vector3d size = max - min;
            Volume = size.x * size.y * size.z;

            if (double.IsInfinity(Volume))
            {
                ThreadSafeDebugLogger.Error("Voxel Volume was infinity; ending voxelization");
                return;
            }

            Vector3d sizeFixed = maxFixed - minFixed;
            double volumeFixed = sizeFixed.x * sizeFixed.y * sizeFixed.z;
            if (double.IsInfinity(volumeFixed) || double.IsNaN(volumeFixed) || volumeFixed <= 0)
                volumeFixed = Volume;

            double elementVol = volumeFixed / elementCount;
            ElementSize = Math.Pow(elementVol, 1d / 3d);
            invElementSize = 1 / ElementSize;

            Vector3d center = volumeFixed == Volume ? (max + min) * 0.5 : (maxFixed + minFixed) * 0.5;
            center = new Vector3d(Math.Round(center.x * invElementSize) * ElementSize,
                                  Math.Round(center.y * invElementSize) * ElementSize,
                                  Math.Round(center.z * invElementSize) * ElementSize);
            var span = new Vector3d(2 * Math.Max(max.x - center.x, center.x - min.x),
                                    2 * Math.Max(max.y - center.y, center.y - min.y),
                                    2 * Math.Max(max.z - center.z, center.z - min.z));

            double tmp = 0.125 * invElementSize;

            xLength = (int)Math.Ceiling(span.x * tmp) + 2;
            yLength = (int)Math.Ceiling(span.y * tmp) + 2;
            zLength = (int)Math.Ceiling(span.z * tmp) + 2;

            lock (clearedChunks)
            {
                while (chunksInUse >= MAX_CHUNKS_ALLOWED)
                {
                    ThreadSafeDebugLogger.Info("Voxel waiting for chunks to be released");
                    Monitor.Wait(clearedChunks);
                }

                chunksInUse += xLength * yLength * zLength;
            }

            xCellLength = xLength * 8;
            yCellLength = yLength * 8;
            zCellLength = zLength * 8;

            var extents = new Vector3d
            {
                x = xLength * 4 * ElementSize,
                y = yLength * 4 * ElementSize,
                z = zLength * 4 * ElementSize
            };

            LocalLowerRightCorner = center - extents;
            Bounds = new Bounds(center, 2 * extents);

            voxelChunks = new VoxelChunk[xLength, yLength, zLength];
            flatChunks = new VoxelChunk[xLength * yLength * zLength];

            try
            {
                BuildVoxel(geoModules, multiThreaded, solidify);
            }
            catch (Exception e)
            {
                ThreadSafeDebugLogger.Exception(e);
            }
        }

        private static int PartPriorityLevel(GeometryPartModule g)
        {
            if (g.part is null)
                return int.MinValue;

            PartModuleList modules = g.part.Modules;

            if (g.HasCrossSectionAdjusters && g.MaxCrossSectionAdjusterArea > 0)
                return int.MaxValue;
            if (modules.Contains("ProceduralFairingSide") || g.part.HasModuleImplementingFast<ModuleProceduralFairing>())
                return 3;
            if (modules.Contains("ProceduralFairingBase"))
                return 2;
            if (g.part.HasModuleImplementingFast<FARControllableSurface>() ||
                g.part.HasModuleImplementingFast<ModuleRCS>() ||
                g.part.HasModuleImplementingFast<ModuleEngines>())
                return 1;

            return -1;
        }

        private void BuildVoxel(List<GeometryPartModule> geoModules, bool multiThreaded, bool solidify)
        {
            threadsQueued = Math.Max(1, Environment.ProcessorCount - 1);

            if (!multiThreaded)
            {
                for (int gi = 0; gi < geoModules.Count; gi++)
                {
                    GeometryPartModule m = geoModules[gi];
                    if (m == null || !m.Valid || m.meshDataList == null)
                        continue;
                    List<GeometryMesh> meshes = m.meshDataList;
                    for (int mi = 0; mi < meshes.Count; mi++)
                    {
                        GeometryMesh mesh = meshes[mi];
                        if (mesh.valid && mesh.gameObjectActiveInHierarchy)
                            UpdateFromMesh(mesh, m.part);
                    }
                }
            }
            else
            {
                int count = threadsQueued;
                for (int i = 0; i < count; i++)
                {
                    var meshParams = new VoxelShellMeshParams(geoModules.Count * i / count,
                                                              (i + 1) * geoModules.Count / count,
                                                              geoModules);
                    ThreadPool.QueueUserWorkItem(UpdateFromMesh, meshParams);
                }

                lock (_locker)
                {
                    while (threadsQueued > 0)
                        Monitor.Wait(_locker);
                }
            }

            if (!solidify)
                return;

            threadsQueued = 2;
            if (multiThreaded)
            {
                var data = new VoxelSolidParams(0, yLength / 2 * 8, true);
                ThreadPool.QueueUserWorkItem(SolidifyVoxel, data);
                data = new VoxelSolidParams(yLength / 2 * 8, yCellLength, false);
                ThreadPool.QueueUserWorkItem(SolidifyVoxel, data);

                lock (_locker)
                {
                    while (threadsQueued > 0)
                        Monitor.Wait(_locker);
                }
            }
            else
            {
                SolidifyVoxel(0, yCellLength, false);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private int FlatChunkIndex(int iSec, int jSec, int kSec)
        {
            return (iSec * yLength + jSec) * zLength + kSec;
        }

        /// <summary>
        ///     Whether the voxel at a point (the vessel's frame, as the voxel model was built in) is filled: a part's shell
        ///     or the inside the model solidified. False outside the model. Any thread, while the model exists.
        /// </summary>
        public bool FilledAt(Vector3d local)
        {
            VoxelChunk[] chunks = flatChunks;
            if (chunks == null)
                return false;
            Vector3d rel = (local - LocalLowerRightCorner) * invElementSize;
            int i = (int)Math.Floor(rel.x), j = (int)Math.Floor(rel.y), k = (int)Math.Floor(rel.z);
            if (i < 0 || j < 0 || k < 0 || i >= xCellLength || j >= yCellLength || k >= zCellLength)
                return false;
            VoxelChunk chunk = chunks[((i >> 3) * yLength + (j >> 3)) * zLength + (k >> 3)];
            return chunk != null && chunk.VoxelPointExistsGlobalIndex(i + 8 * j + 64 * k);
        }

        public void CleanupVoxel()
        {
            RecycleVoxelChunks();
            ClearVisualVoxels();
            debugVessel = null;
        }

        public void RecycleVoxelChunks()
        {
            lock (clearedChunks)
            {
                if (chunksRecycled)
                {
                    ThreadSafeDebugLogger.Warning("Voxel chunks given back twice: the second time ignored\n" + Environment.StackTrace);
                    return;
                }
                chunksRecycled = true;
                RecycleChunksFromArray();
                chunksInUse -= xLength * yLength * zLength;
                Monitor.Pulse(clearedChunks);
            }
        }

        private void RecycleChunksFromArray()
        {
            VoxelChunk[] chunks = flatChunks;
            if (chunks == null)
                return;
            for (int c = 0; c < chunks.Length; c++)
            {
                VoxelChunk chunk = chunks[c];
                if (chunk == null)
                    continue;

                chunk.ClearChunk();
                if (chunk.HighRes != useHigherResVoxels)
                    continue;
                if (clearedChunks.Count < MAX_CHUNKS_IN_QUEUE)
                    clearedChunks.Push(chunk);
                else
                    return;
            }
        }

        // the exposed faces of the voxels each wing panel claims and a part that does not lift owns, by panel, from the
        // last CrossSectionData (DetermineIfPartGetsForcesAndAreas, with FARDebugValues.wingSharedVoxels)
        private readonly Dictionary<Part, VoxelCrossSection.SideAreaValues> wingClaimAreas =
            new Dictionary<Part, VoxelCrossSection.SideAreaValues>(ObjectReferenceEqualityComparer<Part>.Default);

        internal Dictionary<Part, VoxelCrossSection.SideAreaValues> WingClaimAreas => wingClaimAreas;

        private struct SideAreaAccum
        {
            public double iP, iN, jP, jN, kP, kN;
            public double exposedAreaCount;
            public double crossSectionalAreaCount;
            public bool touched;
        }

        public void CrossSectionData(
            VoxelCrossSection[] crossSections,
            Vector3 orientationVector,
            out int frontIndex,
            out int backIndex,
            out double sectionThickness,
            out double maxCrossSectionArea,
            Func<Part, bool> excludeFromShape = null
        )
        {
            wingClaimAreas.Clear();

            Vector4d plane = CalculateEquationOfSweepPlane(orientationVector, out double wInc);

            double x = Math.Abs(plane.x);
            double y = Math.Abs(plane.y);
            double z = Math.Abs(plane.z);

            double elementArea = ElementSize * ElementSize;
            double faceArea = elementArea;

            bool frontIndexFound = false;
            frontIndex = 0;
            backIndex = crossSections.Length - 1;
            sectionThickness = ElementSize;

            var sectionNormalToVesselCoords = Matrix4x4.TRS(Vector3.zero,
                                                            Quaternion.FromToRotation(new Vector3(0, 0, 1),
                                                                orientationVector),
                                                            Vector3.one);
            Matrix4x4 vesselToSectionNormal = sectionNormalToVesselCoords.inverse;

            // Precompute linear transform rows (avoids Matrix4x4.MultiplyVector + Vector3 ctor per voxel)
            float m00 = vesselToSectionNormal.m00, m01 = vesselToSectionNormal.m01, m02 = vesselToSectionNormal.m02;
            float m10 = vesselToSectionNormal.m10, m11 = vesselToSectionNormal.m11, m12 = vesselToSectionNormal.m12;
            float m20 = vesselToSectionNormal.m20, m21 = vesselToSectionNormal.m21, m22 = vesselToSectionNormal.m22;

            var shape = new SectionShape(excludeFromShape,
                                         (int)Math.Ceiling(Math.Sqrt((double)xCellLength * xCellLength +
                                                                     (double)yCellLength * yCellLength +
                                                                     (double)zCellLength * zCellLength)) + 1);
            Vector3d sectionXAxis = sectionNormalToVesselCoords.MultiplyVector(Vector3.right);
            Vector3d sectionYAxis = sectionNormalToVesselCoords.MultiplyVector(Vector3.up);

            // Precompute per-part exclusion flags and flat accumulators indexed by compact partIdx (0 dictionary hashing per voxel)
            int pCount = partCount;
            var partExcluded = new bool[pCount];
            if (excludeFromShape != null)
            {
                for (int p = 1; p < pCount; p++)
                    partExcluded[p] = excludeFromShape(partTable[p]);
            }

            var partAccum = new SideAreaAccum[pCount];
            var touchedParts = new int[pCount];
            int touchedCount = 0;

            bool trackWingShared = FARDebugValues.wingSharedVoxels;
            var wingAccum = trackWingShared ? new SideAreaAccum[pCount] : null;
            var touchedWings = trackWingShared ? new int[pCount] : null;
            int touchedWingCount = 0;

            bool highRes = voxelHighRes;
            byte maxLoc = highRes ? (byte)255 : (byte)15;
            VoxelChunk[] chunks = flatChunks;
            int yLen = yLength;
            int zLen = zLength;

            // Check y first, since it is most likely to be the flow direction
            if (y >= z && y >= x)
            {
                int sectionCount = yCellLength + (int)(xCellLength * x / y + 1) + (int)(zCellLength * z / y + 1);
                sectionCount = Math.Min(sectionCount, crossSections.Length);
                double angleSizeIncreaseFactor = Math.Sqrt((x + y + z) / y);
                elementArea *= angleSizeIncreaseFactor;

                ThreadSafeDebugLogger.Info("Voxel Element CrossSection Area: " + elementArea);

                double invMag = 1 / Math.Sqrt(x * x + y * y + z * z);
                sectionThickness *= y * invMag;

                double invYPlane = 1 / plane.y;
                plane.x *= invYPlane;
                plane.z *= invYPlane;
                plane.w *= invYPlane;
                wInc *= invYPlane;
                plane.w -= 0.5;

                for (int m = 0; m < sectionCount; m++)
                {
                    double areaCount = 0, centx = 0, centy = 0, centz = 0;
                    double i_xx = 0, i_xy = 0, i_yy = 0;

                    Dictionary<Part, VoxelCrossSection.SideAreaValues> partSideAreas = crossSections[m].partSideAreaValues;
                    partSideAreas.Clear();
                    shape.Reset();
                    touchedCount = 0;

                    for (int iOverall = 0; iOverall < xCellLength; iOverall += 8)
                        for (int kOverall = 0; kOverall < zCellLength; kOverall += 8)
                        {
                            int jSect1, jSect3;
                            if (plane.x * plane.z > 0.0)
                            {
                                jSect1 = (int)-(plane.x * iOverall + plane.z * kOverall + plane.w);
                                jSect3 = (int)-(plane.x * (iOverall + 7) + plane.z * (kOverall + 7) + plane.w);
                            }
                            else
                            {
                                jSect1 = (int)-(plane.x * (iOverall + 7) + plane.z * kOverall + plane.w);
                                jSect3 = (int)-(plane.x * iOverall + plane.z * (kOverall + 7) + plane.w);
                            }

                            int jSect2 = (int)((jSect1 + jSect3) * 0.5);
                            int jMin = Math.Min(jSect1, jSect3);
                            int jMax = Math.Max(jSect1, jSect3) + 1;

                            jSect1 = jMin >> 3;
                            jSect2 >>= 3;
                            jSect3 = jMax - 1 >> 3;

                            if (jSect1 >= yLen || jSect3 < 0)
                                continue;

                            int iSect = iOverall >> 3;
                            int kSect = kOverall >> 3;
                            int iBase = iSect * yLen;

                            if (jSect1 == jSect3)
                            {
                                if (jSect1 < 0)
                                    continue;
                                VoxelChunk sect = chunks[(iBase + jSect1) * zLen + kSect];
                                if (sect == null)
                                    continue;

                                for (int i = iOverall; i < iOverall + 8; i++)
                                {
                                    double tmp = plane.x * i + plane.w;
                                    for (int k = kOverall; k < kOverall + 8; k++)
                                    {
                                        int j = (int)-(plane.z * k + tmp);
                                        if (j < jMin || j > jMax)
                                            continue;

                                        ref VoxelCell cell = ref sect.GetVoxelCellRefGlobalIndex(i + 8 * j + 64 * k);
                                        if (cell.PartIndex == 0)
                                            continue;

                                        ProcessSectionVoxel(
                                            ref cell, i, j, k, highRes, maxLoc, faceArea,
                                            partAccum, touchedParts, ref touchedCount,
                                            trackWingShared, wingAccum, touchedWings, ref touchedWingCount,
                                            partExcluded, shape,
                                            m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                            ref areaCount, ref centx, ref centy, ref centz,
                                            ref i_xx, ref i_xy, ref i_yy);
                                    }
                                }
                            }
                            else
                            {
                                VoxelChunk sect1 = jSect1 >= 0 ? chunks[(iBase + jSect1) * zLen + kSect] : null;
                                VoxelChunk sect2 = jSect2 >= 0 && jSect2 < yLen ? chunks[(iBase + jSect2) * zLen + kSect] : null;
                                VoxelChunk sect3 = jSect3 < yLen ? chunks[(iBase + jSect3) * zLen + kSect] : null;
                                if (sect1 == null && sect2 == null && sect3 == null)
                                    continue;

                                for (int i = iOverall; i < iOverall + 8; i++)
                                {
                                    double tmp = plane.x * i + plane.w;
                                    for (int k = kOverall; k < kOverall + 8; k++)
                                    {
                                        int j = (int)-(plane.z * k + tmp);
                                        if (j < jMin || j > jMax)
                                            continue;

                                        int jSect = j >> 3;
                                        VoxelChunk sect = jSect == jSect1 ? sect1
                                                        : jSect == jSect2 ? sect2
                                                        : jSect == jSect3 ? sect3
                                                        : null;
                                        if (sect == null)
                                            continue;

                                        ref VoxelCell cell = ref sect.GetVoxelCellRefGlobalIndex(i + 8 * j + 64 * k);
                                        if (cell.PartIndex == 0)
                                            continue;

                                        ProcessSectionVoxel(
                                            ref cell, i, j, k, highRes, maxLoc, faceArea,
                                            partAccum, touchedParts, ref touchedCount,
                                            trackWingShared, wingAccum, touchedWings, ref touchedWingCount,
                                            partExcluded, shape,
                                            m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                            ref areaCount, ref centx, ref centy, ref centz,
                                            ref i_xx, ref i_xy, ref i_yy);
                                    }
                                }
                            }
                        }

                    FlushPartSideAreas(partAccum, touchedParts, touchedCount, partSideAreas);
                    FinalizeSection(
                        ref crossSections[m], m, areaCount, centx, centy, centz,
                        i_xx, i_xy, i_yy, elementArea,
                        vesselToSectionNormal, sectionNormalToVesselCoords,
                        sectionXAxis, sectionYAxis, shape,
                        ref frontIndexFound, ref frontIndex, ref backIndex);

                    plane.w += wInc;
                }
            }
            else if (x > y && x > z)
            {
                int sectionCount = xCellLength + (int)(yCellLength * y / x + 1) + (int)(zCellLength * z / x + 1);
                sectionCount = Math.Min(sectionCount, crossSections.Length);
                double angleSizeIncreaseFactor = Math.Sqrt((x + y + z) / x);
                elementArea *= angleSizeIncreaseFactor;

                ThreadSafeDebugLogger.Info("Voxel Element CrossSection Area: " + elementArea);

                double invMag = 1 / Math.Sqrt(x * x + y * y + z * z);
                sectionThickness *= x * invMag;

                double i_xx = 0, i_xy = 0, i_yy = 0;

                double invXPlane = 1 / plane.x;
                plane.y *= invXPlane;
                plane.z *= invXPlane;
                plane.w *= invXPlane;
                wInc *= invXPlane;

                for (int m = 0; m < sectionCount; m++)
                {
                    double areaCount = 0, centx = 0, centy = 0, centz = 0;

                    Dictionary<Part, VoxelCrossSection.SideAreaValues> partSideAreas = crossSections[m].partSideAreaValues;
                    partSideAreas.Clear();
                    shape.Reset();
                    touchedCount = 0;

                    for (int jOverall = 0; jOverall < yCellLength; jOverall += 8)
                        for (int kOverall = 0; kOverall < zCellLength; kOverall += 8)
                        {
                            int iSect1, iSect3;
                            if (plane.y * plane.z > 0)
                            {
                                iSect1 = (int)(-(plane.y * jOverall + plane.z * kOverall + plane.w) + 0.5);
                                iSect3 = (int)(-(plane.y * (jOverall + 7) + plane.z * (kOverall + 7) + plane.w) + 0.5);
                            }
                            else
                            {
                                iSect1 = (int)(-(plane.y * (jOverall + 7) + plane.z * kOverall + plane.w) + 0.5);
                                iSect3 = (int)(-(plane.y * jOverall + plane.z * (kOverall + 7) + plane.w) + 0.5);
                            }

                            int iSect2 = (int)((iSect1 + iSect3) * 0.5);
                            int iMin = Math.Min(iSect1, iSect3);
                            int iMax = Math.Max(iSect1, iSect3) + 1;

                            iSect1 = iMin >> 3;
                            iSect2 >>= 3;
                            iSect3 = iMax - 1 >> 3;

                            if (iSect1 >= xLength || iSect3 < 0)
                                continue;

                            int jSect = jOverall >> 3;
                            int kSect = kOverall >> 3;

                            if (iSect1 == iSect3)
                            {
                                if (iSect1 < 0)
                                    continue;
                                VoxelChunk sect = chunks[(iSect1 * yLen + jSect) * zLen + kSect];
                                if (sect == null)
                                    continue;

                                for (int j = jOverall; j < jOverall + 8; j++)
                                {
                                    double tmp = plane.y * j + plane.w;
                                    for (int k = kOverall; k < kOverall + 8; k++)
                                    {
                                        int i = (int)(-(plane.z * k + tmp) + 0.5);
                                        if (i < iMin || i > iMax)
                                            continue;

                                        ref VoxelCell cell = ref sect.GetVoxelCellRefGlobalIndex(i + 8 * j + 64 * k);
                                        if (cell.PartIndex == 0)
                                            continue;

                                        ProcessSectionVoxel(
                                            ref cell, i, j, k, highRes, maxLoc, faceArea,
                                            partAccum, touchedParts, ref touchedCount,
                                            trackWingShared, wingAccum, touchedWings, ref touchedWingCount,
                                            partExcluded, shape,
                                            m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                            ref areaCount, ref centx, ref centy, ref centz,
                                            ref i_xx, ref i_xy, ref i_yy);
                                    }
                                }
                            }
                            else
                            {
                                VoxelChunk sect1 = iSect1 >= 0 ? chunks[(iSect1 * yLen + jSect) * zLen + kSect] : null;
                                VoxelChunk sect2 = iSect2 >= 0 && iSect2 < xLength ? chunks[(iSect2 * yLen + jSect) * zLen + kSect] : null;
                                VoxelChunk sect3 = iSect3 < xLength ? chunks[(iSect3 * yLen + jSect) * zLen + kSect] : null;
                                if (sect1 == null && sect2 == null && sect3 == null)
                                    continue;

                                for (int j = jOverall; j < jOverall + 8; j++)
                                {
                                    double tmp = plane.y * j + plane.w;
                                    for (int k = kOverall; k < kOverall + 8; k++)
                                    {
                                        int i = (int)(-(plane.z * k + tmp) + 0.5);
                                        if (i < iMin || i > iMax)
                                            continue;

                                        int iSect = i >> 3;
                                        VoxelChunk sect = iSect == iSect1 ? sect1
                                                        : iSect == iSect2 ? sect2
                                                        : iSect == iSect3 ? sect3
                                                        : null;
                                        if (sect == null)
                                            continue;

                                        ref VoxelCell cell = ref sect.GetVoxelCellRefGlobalIndex(i + 8 * j + 64 * k);
                                        if (cell.PartIndex == 0)
                                            continue;

                                        ProcessSectionVoxel(
                                            ref cell, i, j, k, highRes, maxLoc, faceArea,
                                            partAccum, touchedParts, ref touchedCount,
                                            trackWingShared, wingAccum, touchedWings, ref touchedWingCount,
                                            partExcluded, shape,
                                            m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                            ref areaCount, ref centx, ref centy, ref centz,
                                            ref i_xx, ref i_xy, ref i_yy);
                                    }
                                }
                            }
                        }

                    FlushPartSideAreas(partAccum, touchedParts, touchedCount, partSideAreas);
                    FinalizeSection(
                        ref crossSections[m], m, areaCount, centx, centy, centz,
                        i_xx, i_xy, i_yy, elementArea,
                        vesselToSectionNormal, sectionNormalToVesselCoords,
                        sectionXAxis, sectionYAxis, shape,
                        ref frontIndexFound, ref frontIndex, ref backIndex);

                    plane.w += wInc;
                }
            }
            else
            {
                int sectionCount = zCellLength + (int)(xCellLength * x / z + 1) + (int)(yCellLength * y / z + 1);
                sectionCount = Math.Min(sectionCount, crossSections.Length);
                double angleSizeIncreaseFactor = Math.Sqrt((x + y + z) / z);
                elementArea *= angleSizeIncreaseFactor;

                ThreadSafeDebugLogger.Info("Voxel Element CrossSection Area: " + elementArea);

                double invMag = 1 / Math.Sqrt(x * x + y * y + z * z);
                sectionThickness *= z * invMag;

                double i_xx = 0, i_xy = 0, i_yy = 0;

                double invZPlane = 1 / plane.z;
                plane.y *= invZPlane;
                plane.x *= invZPlane;
                plane.w *= invZPlane;
                wInc *= invZPlane;

                for (int m = 0; m < sectionCount; m++)
                {
                    double areaCount = 0, centx = 0, centy = 0, centz = 0;

                    Dictionary<Part, VoxelCrossSection.SideAreaValues> partSideAreas = crossSections[m].partSideAreaValues;
                    partSideAreas.Clear();
                    shape.Reset();
                    touchedCount = 0;

                    for (int iOverall = 0; iOverall < xCellLength; iOverall += 8)
                        for (int jOverall = 0; jOverall < yCellLength; jOverall += 8)
                        {
                            int kSect1, kSect3;
                            if (plane.x * plane.y > 0)
                            {
                                kSect1 = (int)(-(plane.x * iOverall + plane.y * jOverall + plane.w) + 0.5);
                                kSect3 = (int)(-(plane.x * (iOverall + 7) + plane.y * (jOverall + 7) + plane.w) + 0.5);
                            }
                            else
                            {
                                kSect1 = (int)(-(plane.x * (iOverall + 7) + plane.y * jOverall + plane.w) + 0.5);
                                kSect3 = (int)(-(plane.x * iOverall + plane.y * (jOverall + 7) + plane.w) + 0.5);
                            }

                            int kSect2 = (int)((kSect1 + kSect3) * 0.5);
                            int kMin = Math.Min(kSect1, kSect3);
                            int kMax = Math.Max(kSect1, kSect3) + 1;

                            kSect1 = kMin >> 3;
                            kSect2 >>= 3;
                            kSect3 = kMax - 1 >> 3;

                            if (kSect1 >= zLen || kSect3 < 0)
                                continue;

                            int ijBase = ((iOverall >> 3) * yLen + (jOverall >> 3)) * zLen;

                            if (kSect1 == kSect3)
                            {
                                if (kSect1 < 0)
                                    continue;
                                VoxelChunk sect = chunks[ijBase + kSect1];
                                if (sect == null)
                                    continue;

                                for (int i = iOverall; i < iOverall + 8; i++)
                                {
                                    double tmp = plane.x * i + plane.w;
                                    for (int j = jOverall; j < jOverall + 8; j++)
                                    {
                                        int k = (int)(-(plane.y * j + tmp) + 0.5);
                                        if (k < kMin || k > kMax)
                                            continue;

                                        ref VoxelCell cell = ref sect.GetVoxelCellRefGlobalIndex(i + 8 * j + 64 * k);
                                        if (cell.PartIndex == 0)
                                            continue;

                                        ProcessSectionVoxel(
                                            ref cell, i, j, k, highRes, maxLoc, faceArea,
                                            partAccum, touchedParts, ref touchedCount,
                                            trackWingShared, wingAccum, touchedWings, ref touchedWingCount,
                                            partExcluded, shape,
                                            m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                            ref areaCount, ref centx, ref centy, ref centz,
                                            ref i_xx, ref i_xy, ref i_yy);
                                    }
                                }
                            }
                            else
                            {
                                VoxelChunk sect1 = kSect1 >= 0 ? chunks[ijBase + kSect1] : null;
                                VoxelChunk sect2 = kSect2 >= 0 && kSect2 < zLen ? chunks[ijBase + kSect2] : null;
                                VoxelChunk sect3 = kSect3 < zLen ? chunks[ijBase + kSect3] : null;
                                if (sect1 == null && sect2 == null && sect3 == null)
                                    continue;

                                for (int i = iOverall; i < iOverall + 8; i++)
                                {
                                    double tmp = plane.x * i + plane.w;
                                    for (int j = jOverall; j < jOverall + 8; j++)
                                    {
                                        int k = (int)(-(plane.y * j + tmp) + 0.5);
                                        if (k < kMin || k > kMax)
                                            continue;

                                        int kSect = k >> 3;
                                        VoxelChunk sect = kSect == kSect1 ? sect1
                                                        : kSect == kSect2 ? sect2
                                                        : kSect == kSect3 ? sect3
                                                        : null;
                                        if (sect == null)
                                            continue;

                                        ref VoxelCell cell = ref sect.GetVoxelCellRefGlobalIndex(i + 8 * j + 64 * k);
                                        if (cell.PartIndex == 0)
                                            continue;

                                        ProcessSectionVoxel(
                                            ref cell, i, j, k, highRes, maxLoc, faceArea,
                                            partAccum, touchedParts, ref touchedCount,
                                            trackWingShared, wingAccum, touchedWings, ref touchedWingCount,
                                            partExcluded, shape,
                                            m00, m01, m02, m10, m11, m12, m20, m21, m22,
                                            ref areaCount, ref centx, ref centy, ref centz,
                                            ref i_xx, ref i_xy, ref i_yy);
                                    }
                                }
                            }
                        }

                    FlushPartSideAreas(partAccum, touchedParts, touchedCount, partSideAreas);
                    FinalizeSection(
                        ref crossSections[m], m, areaCount, centx, centy, centz,
                        i_xx, i_xy, i_yy, elementArea,
                        vesselToSectionNormal, sectionNormalToVesselCoords,
                        sectionXAxis, sectionYAxis, shape,
                        ref frontIndexFound, ref frontIndex, ref backIndex);

                    plane.w += wInc;
                }
            }

            if (trackWingShared && touchedWingCount > 0)
                FlushPartSideAreas(wingAccum, touchedWings, touchedWingCount, wingClaimAreas);

            double denom = 1 / (sectionThickness * sectionThickness);
            maxCrossSectionArea = 0;

            for (int i = frontIndex; i <= backIndex; i++)
            {
                double areaM1, area0, areaP1;
                if (i == frontIndex)
                {
                    areaM1 = crossSections[i].area;
                    area0 = crossSections[i + 1].area;
                    areaP1 = crossSections[i + 2].area;
                }
                else if (i == backIndex)
                {
                    areaM1 = crossSections[i - 2].area;
                    area0 = crossSections[i - 1].area;
                    areaP1 = crossSections[i].area;
                }
                else
                {
                    areaM1 = crossSections[i - 1].area;
                    area0 = crossSections[i].area;
                    areaP1 = crossSections[i + 1].area;
                }

                double areaSecondDeriv = (areaM1 + areaP1 - 2 * area0) * denom;
                crossSections[i].secondAreaDeriv = areaSecondDeriv;

                if (crossSections[i].area > maxCrossSectionArea)
                    maxCrossSectionArea = crossSections[i].area;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private void ProcessSectionVoxel(
            ref VoxelCell cell,
            int i,
            int j,
            int k,
            bool highRes,
            byte maxLoc,
            double faceArea,
            SideAreaAccum[] partAccum,
            int[] touchedParts,
            ref int touchedCount,
            bool trackWingShared,
            SideAreaAccum[] wingAccum,
            int[] touchedWings,
            ref int touchedWingCount,
            bool[] partExcluded,
            SectionShape shape,
            float m00, float m01, float m02,
            float m10, float m11, float m12,
            float m20, float m21, float m22,
            ref double areaCount,
            ref double centx,
            ref double centy,
            ref double centz,
            ref double i_xx,
            ref double i_xy,
            ref double i_yy
        )
        {
            ushort pIdx = cell.PartIndex;
            byte filledPlanes = VoxelPlane.None;
            ref SideAreaAccum acc = ref partAccum[pIdx];
            bool partGetsForces = acc.touched;

            if (i + 1 >= xCellLength || !VoxelPointExistsAtPos(i + 1, j, k))
            {
                acc.iP += faceArea;
                acc.exposedAreaCount++;
                partGetsForces = true;
            }
            else
            {
                filledPlanes |= VoxelPlane.XUp;
            }

            if (i - 1 < 0 || !VoxelPointExistsAtPos(i - 1, j, k))
            {
                acc.iN += faceArea;
                acc.exposedAreaCount++;
                partGetsForces = true;
            }
            else
            {
                filledPlanes |= VoxelPlane.XDown;
            }

            if (j + 1 >= yCellLength || !VoxelPointExistsAtPos(i, j + 1, k))
            {
                acc.jP += faceArea;
                acc.exposedAreaCount++;
                partGetsForces = true;
            }
            else
            {
                filledPlanes |= VoxelPlane.YUp;
            }

            if (j - 1 < 0 || !VoxelPointExistsAtPos(i, j - 1, k))
            {
                acc.jN += faceArea;
                acc.exposedAreaCount++;
                partGetsForces = true;
            }
            else
            {
                filledPlanes |= VoxelPlane.YDown;
            }

            if (k + 1 >= zCellLength || !VoxelPointExistsAtPos(i, j, k + 1))
            {
                acc.kP += faceArea;
                acc.exposedAreaCount++;
                partGetsForces = true;
            }
            else
            {
                filledPlanes |= VoxelPlane.ZUp;
            }

            if (k - 1 < 0 || !VoxelPointExistsAtPos(i, j, k - 1))
            {
                acc.kN += faceArea;
                acc.exposedAreaCount++;
                partGetsForces = true;
            }
            else
            {
                filledPlanes |= VoxelPlane.ZDown;
            }

            if (partGetsForces)
            {
                if (!acc.touched)
                {
                    acc.touched = true;
                    touchedParts[touchedCount++] = pIdx;
                }
                acc.crossSectionalAreaCount++;
            }

            ushort wingIdx = cell.WingIndex;
            if (trackWingShared && wingIdx != 0 && wingIdx != pIdx && partRanks[pIdx].Wing == 0)
            {
                ref SideAreaAccum w = ref wingAccum[wingIdx];
                if (!w.touched)
                {
                    w.touched = true;
                    touchedWings[touchedWingCount++] = wingIdx;
                }
                if ((filledPlanes & VoxelPlane.XUp) == 0) w.iP += faceArea;
                if ((filledPlanes & VoxelPlane.XDown) == 0) w.iN += faceArea;
                if ((filledPlanes & VoxelPlane.YUp) == 0) w.jP += faceArea;
                if ((filledPlanes & VoxelPlane.YDown) == 0) w.jN += faceArea;
                if ((filledPlanes & VoxelPlane.ZUp) == 0) w.kP += faceArea;
                if ((filledPlanes & VoxelPlane.ZDown) == 0) w.kN += faceArea;
            }

            cell.SetFilledSides(filledPlanes, maxLoc);

            double size = cell.GetSize(highRes);
            if (size > 1.0)
                size = 1.0;

            areaCount += size;
            centx += i * size;
            centy += j * size;
            centz += k * size;

            float lx = m00 * i + m01 * j + m02 * k;
            float ly = m10 * i + m11 * j + m12 * k;
            float lz = m20 * i + m21 * j + m22 * k;
            i_xx += lx * lx * size;
            i_xy += lx * ly * size;
            i_yy += ly * ly * size;

            if (!partExcluded[pIdx])
                shape.AddUnchecked(lx, ly, lz, size);
        }

        private void FlushPartSideAreas(
            SideAreaAccum[] accum,
            int[] touched,
            int touchedCount,
            Dictionary<Part, VoxelCrossSection.SideAreaValues> dest
        )
        {
            for (int t = 0; t < touchedCount; t++)
            {
                int pIdx = touched[t];
                ref SideAreaAccum a = ref accum[pIdx];
                Part p = partTable[pIdx];
                if (!(p is null))
                {
                    dest[p] = new VoxelCrossSection.SideAreaValues
                    {
                        iP = a.iP,
                        iN = a.iN,
                        jP = a.jP,
                        jN = a.jN,
                        kP = a.kP,
                        kN = a.kN,
                        exposedAreaCount = a.exposedAreaCount,
                        crossSectionalAreaCount = a.crossSectionalAreaCount
                    };
                }
                a = default;
            }
        }

        private void FinalizeSection(
            ref VoxelCrossSection section,
            int m,
            double areaCount,
            double centx,
            double centy,
            double centz,
            double i_xx,
            double i_xy,
            double i_yy,
            double elementArea,
            in Matrix4x4 vesselToSectionNormal,
            in Matrix4x4 sectionNormalToVesselCoords,
            in Vector3d sectionXAxis,
            in Vector3d sectionYAxis,
            SectionShape shape,
            ref bool frontIndexFound,
            ref int frontIndex,
            ref int backIndex
        )
        {
            var centroid = new Vector3d(centx, centy, centz);
            if (areaCount > 0)
            {
                if (frontIndexFound)
                {
                    backIndex = m;
                }
                else
                {
                    frontIndexFound = true;
                    frontIndex = m;
                }

                centroid /= areaCount;
            }

            Vector3 localCentroid = vesselToSectionNormal.MultiplyVector(centroid);
            i_xx -= areaCount * localCentroid.x * localCentroid.x;
            i_xy -= areaCount * localCentroid.x * localCentroid.y;
            i_yy -= areaCount * localCentroid.y * localCentroid.y;

            double tanPrinAngle = TanPrincipalAxisAngle(i_xx, i_yy, i_xy);
            Vector3 axis1 = new Vector3(1, 0, 0), axis2 = new Vector3(0, 0, 1);
            double flatnessRatio = 1;

            if (!tanPrinAngle.NearlyEqual(0))
            {
                axis1 = new Vector3(1, 0, (float)tanPrinAngle);
                axis1.Normalize();
                axis2 = new Vector3(axis1.z, 0, -axis1.x);

                flatnessRatio = i_xy * axis2.z / axis2.x + i_xx;
                flatnessRatio = (i_xy * tanPrinAngle + i_xx) / flatnessRatio;
                flatnessRatio = Math.Sqrt(Math.Sqrt(flatnessRatio));
            }

            if (double.IsNaN(flatnessRatio))
                flatnessRatio = 1;

            Vector3 principalAxis;
            if (flatnessRatio > 1)
            {
                principalAxis = axis1;
            }
            else
            {
                flatnessRatio = 1 / flatnessRatio;
                principalAxis = axis2;
            }

            if (flatnessRatio > 10)
                flatnessRatio = 10;

            principalAxis = sectionNormalToVesselCoords.MultiplyVector(principalAxis);

            section.centroid = centroid * ElementSize + LocalLowerRightCorner;
            section.bodyCentroid = shape.Cells > 0
                                       ? (Vector3d)sectionNormalToVesselCoords.MultiplyVector((Vector3)shape.MeanLocation) *
                                         ElementSize + LocalLowerRightCorner
                                       : section.centroid;

            if (double.IsNaN(areaCount))
                ThreadSafeDebugLogger.Error("FAR VOXEL ERROR: areacount is NaN at section " + m);

            section.area = areaCount * elementArea;
            section.flatnessRatio = flatnessRatio;
            section.flatNormalVector = principalAxis;
            shape.Finish(ElementSize, elementArea, out section.newtonWidthXLo,
                         out section.newtonWidthXHi, out section.newtonWidthYLo,
                         out section.newtonWidthYHi, out section.newtonBreadthX,
                         out section.newtonBreadthY, out section.bodyArea);
            section.sectionXAxis = sectionXAxis;
            section.sectionYAxis = sectionYAxis;
        }

        private static double TanPrincipalAxisAngle(double Ixx, double Iyy, double Ixy)
        {
            if (Ixx.NearlyEqual(Iyy))
                return 0;

            double tan2Angle = 2d * Ixy / (Ixx - Iyy);
            double tanAngle = Math.Sqrt(1 + tan2Angle * tan2Angle) + 1;
            return tan2Angle / tanAngle;
        }

        public void ClearVisualVoxels()
        {
            if (voxelMesh == null)
                return;
            VoxelizationThreadpool.Instance.RunOnMainThread(() =>
            {
                if (voxelMesh == null) { FARLogger.Debug("Visual voxel has disappeared!"); return; }
                FARLogger.Debug("Clearing visual voxels");
                voxelMesh.gameObject.SetActive(false);
                voxelMesh.Clear();
            });
        }

        public void VisualizeVoxel(Matrix4x4 vesselLocalToWorldMatrix)
        {
            FARLogger.Debug("Creating visual voxels");
            if (voxelMesh == null)
            {
                VoxelizationThreadpool.Instance.RunOnMainThread(() =>
                {
                    if (voxelMesh == null)
                    {
                        Vessel v = debugVessel;
                        voxelMesh = DebugVoxelMesh.Create(v == null ? null : v.vesselTransform);
                        voxelMesh.gameObject.SetActive(false);
                    }
                });
            }
            Matrix4x4 vesselLocalToVoxelMeshMatrix = voxelMesh.transform.worldToLocalMatrix * vesselLocalToWorldMatrix;
            var builder = new DebugVoxel.Builder();
            var tintMap = new PartTint();
            voxelMesh.Clear(builder, xLength * yLength * zLength * 128, false);
            VoxelChunk[] chunks = flatChunks;
            if (chunks != null)
            {
                for (int c = 0; c < chunks.Length; c++)
                    chunks[c]?.VisualizeVoxels(vesselLocalToVoxelMeshMatrix, tintMap, voxelMesh, builder);
            }

            if (FARLogger.IsEnabledFor(LogLevel.Debug))
            {
                StringBuilder sb = StringBuilderCache.Acquire();
                sb.AppendLine("Tints applied:");
                foreach (KeyValuePair<Part, Color> pair in tintMap)
                {
                    sb.Append(pair.Key.name)
                      .Append(" (")
                      .Append(pair.Key.persistentId)
                      .Append(") = ")
                      .AppendLine(pair.Value.ToString());
                }

                FARLogger.Debug(sb);
                sb.Release();
            }

            VoxelizationThreadpool.Instance.RunOnMainThread(() =>
            {
                voxelMesh.Apply(builder);
                voxelMesh.gameObject.SetActive(true);
            });
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private VoxelChunk GetOrCreateChunk(int iSec, int jSec, int kSec)
        {
            int cIdx = (iSec * yLength + jSec) * zLength + kSec;
            VoxelChunk section = Volatile.Read(ref flatChunks[cIdx]);
            if (section != null)
                return section;

            lock (voxelChunks)
            {
                section = flatChunks[cIdx];
                if (section != null)
                    return section;

                lock (clearedChunks)
                {
                    if (clearedChunks.Count > 0)
                        section = clearedChunks.Pop();
                }

                Vector3d corner = LocalLowerRightCorner + new Vector3d(iSec, jSec, kSec) * (ElementSize * 8);
                if (section == null)
                    section = new VoxelChunk(ElementSize, corner, iSec * 8, jSec * 8, kSec * 8,
                                             partTable, partRanks, partToIndex, voxelHighRes);
                else
                    section.SetChunk(ElementSize, corner, iSec * 8, jSec * 8, kSec * 8,
                                     partTable, partRanks, partToIndex, voxelHighRes);

                voxelChunks[iSec, jSec, kSec] = section;
                Volatile.Write(ref flatChunks[cIdx], section);
                return section;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private VoxelChunk GetOrCreateChunkNoLock(int iSec, int jSec, int kSec)
        {
            int cIdx = (iSec * yLength + jSec) * zLength + kSec;
            VoxelChunk section = flatChunks[cIdx];
            if (section != null)
                return section;

            lock (clearedChunks)
            {
                if (clearedChunks.Count > 0)
                    section = clearedChunks.Pop();
            }

            Vector3d corner = LocalLowerRightCorner + new Vector3d(iSec, jSec, kSec) * (ElementSize * 8);
            if (section == null)
                section = new VoxelChunk(ElementSize, corner, iSec * 8, jSec * 8, kSec * 8,
                                         partTable, partRanks, partToIndex, voxelHighRes);
            else
                section.SetChunk(ElementSize, corner, iSec * 8, jSec * 8, kSec * 8,
                                 partTable, partRanks, partToIndex, voxelHighRes);

            voxelChunks[iSec, jSec, kSec] = section;
            flatChunks[cIdx] = section;
            return section;
        }

        // Only use to change size, not part (used during SolidifyLoop on disjoint j-halves)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private void SetVoxelPointNoLock(int i, int j, int k)
        {
            VoxelChunk section = GetOrCreateChunkNoLock(i >> 3, j >> 3, k >> 3);
            section.SetVoxelPointGlobalIndexNoLock(i + j * 8 + k * 64, maxLocationByte);
        }

        // Use when guaranteed no simultaneous writes to the same chunk (used during SolidifyLoop)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private void SetVoxelPointByPartIndexNoLock(int i, int j, int k, ushort partIdx)
        {
            VoxelChunk section = GetOrCreateChunkNoLock(i >> 3, j >> 3, k >> 3);
            section.SetVoxelPointByPartIndexNoLock(i + j * 8 + k * 64, partIdx, maxLocationByte);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private bool VoxelPointExistsAtPos(int i, int j, int k)
        {
            VoxelChunk section = flatChunks[((i >> 3) * yLength + (j >> 3)) * zLength + (k >> 3)];
            return section != null && section.VoxelPointExistsGlobalIndex(i + j * 8 + k * 64);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private ushort GetPartIndexAtVoxelPos(int i, int j, int k)
        {
            VoxelChunk section = flatChunks[((i >> 3) * yLength + (j >> 3)) * zLength + (k >> 3)];
            return section != null ? section.GetVoxelPartIndexGlobalIndex(i + j * 8 + k * 64) : (ushort)0;
        }

        private void UpdateFromMesh(object meshParamsObject)
        {
            try
            {
                if (VoxelizationThreadpool.RunInMainThread)
                {
                    var meshes = new List<GeometryMesh>();
                    VoxelizationThreadpool.Instance.RunOnMainThread(() =>
                    {
                        var meshParams = (VoxelShellMeshParams)meshParamsObject;
                        for (int i = meshParams.lowerIndex; i < meshParams.upperIndex; i++)
                        {
                            GeometryPartModule module = meshParams.modules[i];
                            if (module == null || !module.Valid || module.meshDataList == null)
                                continue;

                            foreach (GeometryMesh mesh in module.meshDataList)
                                lock (mesh)
                                {
                                    if (mesh.meshTransform != null && mesh.gameObjectActiveInHierarchy && mesh.valid)
                                        meshes.Add(mesh);
                                }
                        }
                    });
                    for (int i = 0; i < meshes.Count; i++)
                        UpdateFromMesh(meshes[i], meshes[i].part);
                }
                else
                {
                    var meshParams = (VoxelShellMeshParams)meshParamsObject;
                    for (int i = meshParams.lowerIndex; i < meshParams.upperIndex; i++)
                    {
                        GeometryPartModule module = meshParams.modules[i];
                        if (module == null || !module.Valid || module.meshDataList == null)
                            continue;

                        List<GeometryMesh> meshList = module.meshDataList;
                        for (int mi = 0; mi < meshList.Count; mi++)
                        {
                            GeometryMesh mesh = meshList[mi];
                            bool updateFromMesh = false;
                            lock (mesh)
                            {
                                if (mesh.meshTransform != null && mesh.gameObjectActiveInHierarchy && mesh.valid)
                                    updateFromMesh = true;
                            }

                            if (updateFromMesh)
                                UpdateFromMesh(mesh, mesh.part);
                        }
                    }
                }
            }
            catch (Exception e)
            {
                ThreadSafeDebugLogger.Exception(e);
            }
            finally
            {
                lock (_locker)
                {
                    threadsQueued--;
                    Monitor.Pulse(_locker);
                }
            }
        }

        private unsafe void UpdateFromMesh(GeometryMesh mesh, Part part)
        {
            Vector3[] verts = mesh.vertices;
            int[] tris = mesh.triangles;
            if (verts == null || tris == null || tris.Length < 3)
                return;

            ushort partIdx = 0;
            if (!(part is null) && partToIndex != null)
                partToIndex.TryGetValue(part, out partIdx);

            VoxelWrite[] writeBuf = tlsWriteBuffer;
            if (writeBuf == null)
                tlsWriteBuffer = writeBuf = new VoxelWrite[WRITE_BUFFER_SIZE];

            double3 corner = new double3(LocalLowerRightCorner.x, LocalLowerRightCorner.y, LocalLowerRightCorner.z);
            double area = 0, axisArea = 0;
            int triStart = 0;
            int triEnd = tris.Length - (tris.Length % 3);

            fixed (Vector3* vPtr = verts)
            fixed (int* tPtr = tris)
            fixed (VoxelWrite* wPtr = writeBuf)
            {
                while (triStart < triEnd)
                {
                    int nextTri = VoxelBurstKernels.RasterizeMeshTriangles(
                        (float3*)vPtr, tPtr, triStart, triEnd,
                        ref corner, invElementSize,
                        xCellLength, yCellLength, zCellLength,
                        mesh.invertXYZ, maxLocation,
                        wPtr, WRITE_BUFFER_SIZE, out int writeCount,
                        ref area, ref axisArea);

                    if (writeCount > 0)
                        FlushVoxelWrites(writeBuf, writeCount, partIdx);

                    if (nextTri <= triStart)
                        break; // safety guard against infinite loop
                    triStart = nextTri;
                }
            }

            if (part is null || !(area > 0))
                return;
            lock (partSurfaceSums)
            {
                if (!partSurfaceSums.TryGetValue(part, out double[] sums))
                    partSurfaceSums[part] = sums = new double[2];
                sums[0] += area;
                sums[1] += axisArea;
            }
        }

        private void FlushVoxelWrites(VoxelWrite[] writes, int count, ushort partIdx)
        {
            int yLen = yLength;
            int zLen = zLength;
            int runStart = 0;
            ref VoxelWrite first = ref writes[0];
            int curISec = first.I >> 3;
            int curJSec = first.J >> 3;
            int curKSec = first.K >> 3;
            int curFlat = (curISec * yLen + curJSec) * zLen + curKSec;

            for (int idx = 1; idx < count; idx++)
            {
                ref VoxelWrite w = ref writes[idx];
                int iSec = w.I >> 3;
                int jSec = w.J >> 3;
                int kSec = w.K >> 3;
                int flat = (iSec * yLen + jSec) * zLen + kSec;
                if (flat != curFlat)
                {
                    VoxelChunk chunk = GetOrCreateChunk(curISec, curJSec, curKSec);
                    chunk.ApplyWriteBatch(writes, runStart, idx, partIdx);
                    runStart = idx;
                    curISec = iSec;
                    curJSec = jSec;
                    curKSec = kSec;
                    curFlat = flat;
                }
            }

            VoxelChunk lastChunk = GetOrCreateChunk(curISec, curJSec, curKSec);
            lastChunk.ApplyWriteBatch(writes, runStart, count, partIdx);
        }

        private Vector4d CalculateEquationOfSweepPlane(Vector3 normalVector, out double wInc)
        {
            var result = new Vector4(normalVector.x, normalVector.y, normalVector.z);

            if (result.x > 0)
                result.w -= result.x * xCellLength;
            if (result.y > 0)
                result.w -= result.y * yCellLength;
            if (result.z > 0)
                result.w -= result.z * zCellLength;

            float x = Math.Abs(result.x);
            float y = Math.Abs(result.y);
            float z = Math.Abs(result.z);

            if (y >= x && y >= z)
                wInc = y;
            else if (x > y && x > z)
                wInc = x;
            else
                wInc = z;

            return result;
        }

        private void SolidifyVoxel(object uncastData)
        {
            var parameters = (VoxelSolidParams)uncastData;
            try
            {
                SolidifyVoxel(parameters.lowJ, parameters.highJ, parameters.increasingJ);
            }
            catch (Exception e)
            {
                ThreadSafeDebugLogger.Exception(e);
            }
            finally
            {
                lock (_locker)
                {
                    threadsQueued--;
                    Monitor.Pulse(_locker);
                }
            }
        }

        private void SolidifyVoxel(int lowJ, int highJ, bool increasingJ)
        {
            SweepWorkspace ws;
            lock (clearedWorkspaces)
            {
                while (clearedWorkspaces.Count == 0)
                    Monitor.Wait(clearedWorkspaces);

                ws = clearedWorkspaces.Pop();
            }

            try
            {
                int cellTotal = xCellLength * zCellLength;
                ws.EnsureCapacity(cellTotal);

                if (increasingJ)
                    for (int j = lowJ; j < highJ; j++)
                        SolidifyLoop(j, j - 1, ws);
                else
                    for (int j = highJ - 1; j >= lowJ; j--)
                        SolidifyLoop(j, j + 1, ws);
            }
            catch (Exception e)
            {
                ThreadSafeDebugLogger.Exception(e);
            }
            finally
            {
                ws.Reset(xCellLength * zCellLength);
                lock (clearedWorkspaces)
                {
                    clearedWorkspaces.Push(ws);
                    Monitor.Pulse(clearedWorkspaces);
                }
            }
        }

        private void SolidifyLoop(int j, int lastJ, SweepWorkspace ws)
        {
            SweepCell[] plane = ws.Plane;
            int[] activeIdx = ws.ActiveIdx;
            int[] inactiveList = ws.InactiveList;
            int[] inactivePos = ws.InactivePos;
            int activeCount = 0;
            int inactiveCount = ws.InactiveCount;

            int xLen = xCellLength;
            int zLen = zCellLength;

            // Pass 1: iterate across the cross-section plane to add voxel shell and mark active interior points
            for (int i = 0; i < xLen; i++)
            {
                int rowBase = i * zLen;
                for (int k = 0; k < zLen; k++)
                {
                    int cellIdx = rowBase + k;
                    ref SweepCell pt = ref plane[cellIdx];
                    ushort pIdx = GetPartIndexAtVoxelPos(i, j, k);

                    if (pt.Mark == SweepMark.Clear)
                    {
                        if (pIdx == 0)
                            continue;
                        pt.Mark = SweepMark.VoxelShell;
                        pt.PartIdx = pIdx;
                        pt.JLastInactive = j;
                        pt.DuctingParts = false;
                    }
                    else
                    {
                        if (pIdx == 0)
                        {
                            if (pt.Mark == SweepMark.VoxelShell)
                            {
                                activeIdx[activeCount++] = cellIdx;
                                pt.Mark = SweepMark.Active;
                            }
                            else if (pt.Mark == SweepMark.VoxelShellPreviouslyInterior)
                            {
                                activeIdx[activeCount++] = cellIdx;
                                pt.Mark = SweepMark.ActivePassedThroughInternalShell;
                            }
                        }
                        else if (pt.Mark != SweepMark.VoxelShell &&
                                 pt.Mark != SweepMark.VoxelShellPreviouslyInterior)
                        {
                            int pos = inactivePos[cellIdx];
                            if (pos >= 0)
                            {
                                int last = inactiveList[--inactiveCount];
                                inactiveList[pos] = last;
                                inactivePos[last] = pos;
                                inactivePos[cellIdx] = -1;
                            }

                            pt.Mark = SweepMark.VoxelShellPreviouslyInterior;
                            pt.PartIdx = pIdx;
                            pt.JLastInactive = j;
                        }
                    }
                }
            }

            // Pass 2: flood-fill active interior candidates without LINQ or HashSet allocations
            for (int a = 0; a < activeCount; a++)
            {
                int cellIdx = activeIdx[a];
                int ci = cellIdx / zLen;
                int ck = cellIdx - ci * zLen;

                int n0 = ci + 1 < xLen ? cellIdx + zLen : -1;
                int n1 = ci - 1 > 0 ? cellIdx - zLen : -1;
                int n2 = ck + 1 < zLen ? cellIdx + 1 : -1;
                int n3 = ck - 1 > 0 ? cellIdx - 1 : -1;

                bool remove =
                    n0 < 0 || plane[n0].Mark == SweepMark.Clear ||
                    n1 < 0 || plane[n1].Mark == SweepMark.Clear ||
                    n2 < 0 || plane[n2].Mark == SweepMark.Clear ||
                    n3 < 0 || plane[n3].Mark == SweepMark.Clear;

                ref SweepCell cur = ref plane[cellIdx];
                if (remove)
                {
                    if (n0 >= 0 && plane[n0].Mark == SweepMark.InactiveInterior)
                        WakeInactiveNeighbor(n0, plane, activeIdx, ref activeCount, inactiveList, inactivePos, ref inactiveCount);
                    if (n1 >= 0 && plane[n1].Mark == SweepMark.InactiveInterior)
                        WakeInactiveNeighbor(n1, plane, activeIdx, ref activeCount, inactiveList, inactivePos, ref inactiveCount);
                    if (n2 >= 0 && plane[n2].Mark == SweepMark.InactiveInterior)
                        WakeInactiveNeighbor(n2, plane, activeIdx, ref activeCount, inactiveList, inactivePos, ref inactiveCount);
                    if (n3 >= 0 && plane[n3].Mark == SweepMark.InactiveInterior)
                        WakeInactiveNeighbor(n3, plane, activeIdx, ref activeCount, inactiveList, inactivePos, ref inactiveCount);

                    cur.Mark = SweepMark.Clear;
                    cur.DuctingParts = false;
                    cur.PartIdx = 0;
                }
                else
                {
                    if (cur.Mark == SweepMark.ActivePassedThroughInternalShell)
                    {
                        if (cur.DuctingParts)
                        {
                            if (cur.JLastInactive < j)
                                for (int mJ = cur.JLastInactive; mJ < j; mJ++)
                                    SetVoxelPointByPartIndexNoLock(ci, mJ, ck, cur.PartIdx);
                            else
                                for (int mJ = lastJ; mJ <= cur.JLastInactive; mJ++)
                                    SetVoxelPointByPartIndexNoLock(ci, mJ, ck, cur.PartIdx);
                        }
                        else
                        {
                            if (cur.JLastInactive < j)
                                for (int mJ = cur.JLastInactive; mJ < j; mJ++)
                                    SetVoxelPointNoLock(ci, mJ, ck);
                            else
                                for (int mJ = lastJ; mJ <= cur.JLastInactive; mJ++)
                                    SetVoxelPointNoLock(ci, mJ, ck);
                        }
                    }

                    cur.Mark = SweepMark.InactiveInterior;
                    cur.DuctingParts = false;
                    if (inactivePos[cellIdx] < 0)
                    {
                        inactivePos[cellIdx] = inactiveCount;
                        inactiveList[inactiveCount++] = cellIdx;
                    }
                }
            }

            ws.InactiveCount = inactiveCount;

            // Pass 3: fill all remaining inactive interior points
            for (int idx = 0; idx < inactiveCount; idx++)
            {
                int cellIdx = inactiveList[idx];
                int ci = cellIdx / zLen;
                int ck = cellIdx - ci * zLen;
                SetVoxelPointByPartIndexNoLock(ci, j, ck, plane[cellIdx].PartIdx);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static void WakeInactiveNeighbor(
            int nIdx,
            SweepCell[] plane,
            int[] activeIdx,
            ref int activeCount,
            int[] inactiveList,
            int[] inactivePos,
            ref int inactiveCount
        )
        {
            int pos = inactivePos[nIdx];
            if (pos >= 0)
            {
                int last = inactiveList[--inactiveCount];
                inactiveList[pos] = last;
                inactivePos[last] = pos;
                inactivePos[nIdx] = -1;
            }

            plane[nIdx].Mark = SweepMark.Active;
            activeIdx[activeCount++] = nIdx;
        }

        private static class SweepMark
        {
            public const byte Clear = 0;
            public const byte VoxelShell = 1;
            public const byte VoxelShellPreviouslyInterior = 2;
            public const byte Active = 3;
            public const byte ActivePassedThroughInternalShell = 4;
            public const byte InactiveInterior = 5;
        }

        private struct SweepCell
        {
            public ushort PartIdx;
            public byte Mark;
            public bool DuctingParts;
            public int JLastInactive;
        }

        private sealed class SweepWorkspace
        {
            public SweepCell[] Plane = Array.Empty<SweepCell>();
            public int[] ActiveIdx = Array.Empty<int>();
            public int[] InactiveList = Array.Empty<int>();
            public int[] InactivePos = Array.Empty<int>();
            public int InactiveCount;

            public void EnsureCapacity(int cellTotal)
            {
                if (Plane.Length < cellTotal)
                {
                    Plane = new SweepCell[cellTotal];
                    ActiveIdx = new int[cellTotal];
                    InactiveList = new int[cellTotal];
                    InactivePos = new int[cellTotal];
                }
                for (int i = 0; i < cellTotal; i++)
                    InactivePos[i] = -1;
                InactiveCount = 0;
            }

            public void Reset(int cellTotal)
            {
                int n = Math.Min(cellTotal, Plane.Length);
                Array.Clear(Plane, 0, n);
                InactiveCount = 0;
            }
        }

        private struct VoxelSolidParams
        {
            public readonly int lowJ;
            public readonly int highJ;
            public readonly bool increasingJ;

            public VoxelSolidParams(int lowJ, int highJ, bool increasingJ)
            {
                this.lowJ = lowJ;
                this.highJ = highJ;
                this.increasingJ = increasingJ;
            }
        }

        private struct VoxelShellMeshParams
        {
            public readonly List<GeometryPartModule> modules;
            public readonly int lowerIndex;
            public readonly int upperIndex;

            public VoxelShellMeshParams(int lowerIndex, int upperIndex, List<GeometryPartModule> modules)
            {
                this.lowerIndex = lowerIndex;
                this.upperIndex = upperIndex;
                this.modules = modules;
            }
        }
    }
}
