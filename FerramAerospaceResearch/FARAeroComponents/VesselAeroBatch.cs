using System;
using System.Collections.Generic;
using ferram4;
using FerramAerospaceResearch.Aero;
using Unity.Mathematics;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    /// <summary>
    /// Flat, cache-friendly baked representation of a vessel's <see cref="FARAeroSection"/> list
    /// for single-call <see cref="AeroSectionBurstKernels"/> evaluation in flight, live predictions,
    /// off-thread snapshots, and parallel editor sweeps.
    /// </summary>
    internal sealed class VesselAeroBatch
    {
        private sealed class PredictionSlotScratch
        {
            public AeroSectionHeader[] Headers = Array.Empty<AeroSectionHeader>();
            public AeroPredictionPartState[] PartStates = Array.Empty<AeroPredictionPartState>();

            public void EnsureHeaders(int sectionCount)
            {
                if (Headers.Length < sectionCount)
                    Headers = new AeroSectionHeader[Math.Max(sectionCount, Math.Max(16, Headers.Length * 2))];
            }

            public void EnsurePartStates(int partCount)
            {
                if (PartStates.Length < partCount)
                    PartStates = new AeroPredictionPartState[Math.Max(partCount, Math.Max(16, PartStates.Length * 2))];
            }
        }

        private static readonly PredictionSlotScratch[] SlotScratches = CreateSlotScratches();

        private static PredictionSlotScratch[] CreateSlotScratches()
        {
            var arr = new PredictionSlotScratch[SimThreadContext.MaxSlots];
            for (int i = 0; i < arr.Length; i++)
                arr[i] = new PredictionSlotScratch();
            return arr;
        }

        internal FARAeroSection[] Sections = Array.Empty<FARAeroSection>();
        internal int SectionCount;

        internal FARAeroPartModule[] Modules = Array.Empty<FARAeroPartModule>();
        internal int PartCount;

        internal AeroPartSectionEntry[] Entries = Array.Empty<AeroPartSectionEntry>();
        internal int EntryCount;

        // Non-null for snapshots and parallel sweeps whose part transforms are frozen across many calls.
        internal AeroPredictionPartState[] FrozenPartStates;
        internal bool HasForceModifiers;

        // Reusable main-thread flight buffers (Slot 0 only).
        private AeroSectionHeader[] flightHeaders = Array.Empty<AeroSectionHeader>();
        private AeroPartKinematics[] flightKinematics = Array.Empty<AeroPartKinematics>();
        private AeroPartForceAccum[] flightAccum = Array.Empty<AeroPartForceAccum>();

        // Reusable bake-time map for flight re-voxelizations.
        private readonly Dictionary<FARAeroPartModule, int> bakeModuleIndex =
            new Dictionary<FARAeroPartModule, int>(ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);

        /// <summary>
        /// Bakes (or re-bakes in place) static section/part tables after voxelization finishes on the main thread.
        /// </summary>
        public void BakeForFlight(IList<FARAeroSection> sections)
        {
            FrozenPartStates = null;
            HasForceModifiers = false;
            bakeModuleIndex.Clear();

            if (sections == null || sections.Count == 0)
            {
                SectionCount = 0;
                PartCount = 0;
                EntryCount = 0;
                return;
            }

            int secCount = 0;
            int totalEntries = 0;
            for (int i = 0; i < sections.Count; i++)
            {
                FARAeroSection s = sections[i];
                if (s == null)
                    continue;
                secCount++;
                totalEntries += s.PartDataList.Count;
            }

            if (Sections.Length < secCount)
                Sections = new FARAeroSection[Math.Max(secCount, Sections.Length * 2)];
            if (Entries.Length < totalEntries)
                Entries = new AeroPartSectionEntry[Math.Max(totalEntries, Entries.Length * 2)];

            int sIdx = 0;
            int pCount = 0;
            int eIdx = 0;

            for (int i = 0; i < sections.Count; i++)
            {
                FARAeroSection s = sections[i];
                if (s == null)
                    continue;
                Sections[sIdx] = s;

                List<FARAeroSection.PartData> list = s.PartDataList;
                for (int j = 0; j < list.Count; j++)
                {
                    FARAeroSection.PartData pd = list[j];
                    FARAeroPartModule m = pd.aeroModule;
                    if (m is null)
                        continue;

                    if (!bakeModuleIndex.TryGetValue(m, out int pIdx))
                    {
                        pIdx = pCount++;
                        bakeModuleIndex[m] = pIdx;
                        if (Modules.Length < pCount)
                        {
                            var grown = new FARAeroPartModule[Math.Max(pCount, Math.Max(16, Modules.Length * 2))];
                            Array.Copy(Modules, grown, pCount - 1);
                            Modules = grown;
                        }

                        Modules[pIdx] = m;
                    }

                    Entries[eIdx++] = MakeEntry(sIdx, pIdx, in pd);
                }

                sIdx++;
            }

            // Clear any trailing references from a larger previous voxelization so GC can reclaim removed parts.
            if (SectionCount > sIdx)
                Array.Clear(Sections, sIdx, SectionCount - sIdx);
            if (PartCount > pCount)
                Array.Clear(Modules, pCount, PartCount - pCount);

            SectionCount = sIdx;
            PartCount = pCount;
            EntryCount = eIdx;
            bakeModuleIndex.Clear();

            if (flightHeaders.Length < SectionCount)
                flightHeaders = new AeroSectionHeader[Math.Max(SectionCount, Math.Max(16, flightHeaders.Length * 2))];
            if (flightKinematics.Length < PartCount)
                flightKinematics = new AeroPartKinematics[Math.Max(PartCount, Math.Max(16, flightKinematics.Length * 2))];
            if (flightAccum.Length < PartCount)
                flightAccum = new AeroPartForceAccum[Math.Max(PartCount, Math.Max(16, flightAccum.Length * 2))];
        }

        /// <summary>
        /// Builds an immutable snapshot batch with pre-baked <see cref="FrozenPartStates"/>
        /// safe for concurrent off-thread predictions across all <see cref="SimThreadContext"/> slots.
        /// </summary>
        public static VesselAeroBatch BakeForSnapshot(
            FARAeroSection[] sections,
            FARAeroPartModule[] modules,
            FARAeroPartModule.SnapshotState[] moduleStates,
            bool hasForceModifiers)
        {
            var batch = new VesselAeroBatch
            {
                Sections = sections ?? Array.Empty<FARAeroSection>(),
                SectionCount = sections?.Length ?? 0,
                Modules = modules ?? Array.Empty<FARAeroPartModule>(),
                PartCount = modules?.Length ?? 0,
                HasForceModifiers = hasForceModifiers
            };

            if (batch.SectionCount == 0 || batch.PartCount == 0)
            {
                batch.FrozenPartStates = Array.Empty<AeroPredictionPartState>();
                return batch;
            }

            var indexMap = new Dictionary<FARAeroPartModule, int>(
                batch.PartCount,
                ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);
            var frozen = new AeroPredictionPartState[batch.PartCount];
            for (int p = 0; p < batch.PartCount; p++)
            {
                indexMap[modules[p]] = p;
                FARAeroPartModule.SnapshotState st = moduleStates[p];
                frozen[p] = MakeFrozenPartState(in st.Geom, st.AngularVelocity, st.CoMOffset);
            }

            int totalEntries = 0;
            for (int s = 0; s < batch.SectionCount; s++)
            {
                FARAeroSection sec = sections[s];
                if (sec != null)
                    totalEntries += sec.PartDataList.Count;
            }

            var entries = new AeroPartSectionEntry[totalEntries];
            int eIdx = 0;
            for (int s = 0; s < batch.SectionCount; s++)
            {
                FARAeroSection sec = sections[s];
                if (sec == null)
                    continue;
                List<FARAeroSection.PartData> list = sec.PartDataList;
                for (int j = 0; j < list.Count; j++)
                {
                    FARAeroSection.PartData pd = list[j];
                    if (pd.aeroModule is null || !indexMap.TryGetValue(pd.aeroModule, out int pIdx))
                        continue;
                    entries[eIdx++] = MakeEntry(s, pIdx, in pd);
                }
            }

            batch.Entries = entries;
            batch.EntryCount = eIdx;
            batch.FrozenPartStates = frozen;
            return batch;
        }

        /// <summary>
        /// Builds an immutable batch for a parallel editor sweep where every part has <c>SimGeom</c> frozen.
        /// </summary>
        public static VesselAeroBatch BakeForSweep(IList<FARAeroSection> sections)
        {
            var batch = new VesselAeroBatch();
            if (sections == null || sections.Count == 0)
            {
                batch.FrozenPartStates = Array.Empty<AeroPredictionPartState>();
                return batch;
            }

            var secList = new List<FARAeroSection>(sections.Count);
            var modIndex = new Dictionary<FARAeroPartModule, int>(
                ObjectReferenceEqualityComparer<FARAeroPartModule>.Default);
            var frozenList = new List<AeroPredictionPartState>();
            var entryList = new List<AeroPartSectionEntry>();

            for (int i = 0; i < sections.Count; i++)
            {
                FARAeroSection s = sections[i];
                if (s == null)
                    continue;
                int sIdx = secList.Count;
                secList.Add(s);

                List<FARAeroSection.PartData> list = s.PartDataList;
                for (int j = 0; j < list.Count; j++)
                {
                    FARAeroSection.PartData pd = list[j];
                    FARAeroPartModule m = pd.aeroModule;
                    if (m is null || !m.SimGeom.HasValue)
                        continue;

                    if (!modIndex.TryGetValue(m, out int pIdx))
                    {
                        pIdx = frozenList.Count;
                        modIndex[m] = pIdx;
                        FrozenPartTransform geom = m.SimGeom.Value;
                        frozenList.Add(MakeFrozenPartState(in geom, m.partLocalAngVel, m.SimCoMOffset));
                    }

                    entryList.Add(MakeEntry(sIdx, pIdx, in pd));
                }
            }

            batch.Sections = secList.ToArray();
            batch.SectionCount = batch.Sections.Length;
            batch.PartCount = frozenList.Count;
            batch.FrozenPartStates = frozenList.ToArray();
            batch.Entries = entryList.ToArray();
            batch.EntryCount = batch.Entries.Length;
            return batch;
        }

        /// <summary>
        /// Evaluates all body aero sections in one Burst pass during flight and accumulates local forces/torques
        /// into each <see cref="FARAeroPartModule"/>. Modded parts carrying an <c>AeroForceModifier</c> are skipped
        /// by Burst and handled identically via managed fallback.
        /// </summary>
        public unsafe void EvaluateFlight(
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            float skinFrictionDrag)
        {
            if (EntryCount == 0 || SectionCount == 0 || PartCount == 0)
                return;

            bool anyForceModifier = false;
            for (int p = 0; p < PartCount; p++)
            {
                FARAeroPartModule m = Modules[p];
                if (m != null && m.part != null)
                {
                    bool hasMod = m.AeroForceModifier != null;
                    if (hasMod)
                        anyForceModifier = true;
                    Vector3 vel = m.partLocalVel;
                    Vector3 angVel = m.partLocalAngVel;
                    Vector3 com = m.part.CoMOffset;
                    flightKinematics[p] = new AeroPartKinematics
                    {
                        LocalVel = new float3(vel.x, vel.y, vel.z),
                        LocalAngVel = new float3(angVel.x, angVel.y, angVel.z),
                        CoMOffset = new float3(com.x, com.y, com.z),
                        Valid = 1,
                        HasForceModifier = hasMod ? (byte)1 : (byte)0
                    };
                }
                else
                {
                    flightKinematics[p] = default;
                }
            }

            for (int s = 0; s < SectionCount; s++)
                Sections[s].FillBatchHeader(machNumber, skinFrictionDrag, out flightHeaders[s]);

            BurstCurveSegment[] cfMach = FARAeroSection.CrossFlowMachBurstSegments;
            BurstCurveSegment[] cfRe = FARAeroSection.CrossFlowReynoldsBurstSegments;

            fixed (AeroSectionHeader* hdrPtr = flightHeaders)
            fixed (AeroPartSectionEntry* entPtr = Entries)
            fixed (AeroPartKinematics* partPtr = flightKinematics)
            fixed (AeroPartForceAccum* accPtr = flightAccum)
            fixed (BurstCurveSegment* cfMachPtr = cfMach)
            fixed (BurstCurveSegment* cfRePtr = cfRe)
            {
                AeroSectionBurstKernels.EvaluateFlightBatch(
                    hdrPtr,
                    entPtr,
                    EntryCount,
                    partPtr,
                    accPtr,
                    PartCount,
                    machNumber,
                    reynoldsPerUnitLength,
                    pseudoKnudsenNumber,
                    cfMachPtr,
                    cfMach.Length,
                    cfRePtr,
                    cfRe.Length);
            }

            for (int p = 0; p < PartCount; p++)
            {
                if (flightKinematics[p].Valid == 0)
                    continue;
                AeroPartForceAccum acc = flightAccum[p];
                if (acc.LocalForce.x != 0f || acc.LocalForce.y != 0f || acc.LocalForce.z != 0f ||
                    acc.LocalTorque.x != 0f || acc.LocalTorque.y != 0f || acc.LocalTorque.z != 0f)
                {
                    Modules[p].AddPrecomputedLocalForceAndTorque(
                        new Vector3(acc.LocalForce.x, acc.LocalForce.y, acc.LocalForce.z),
                        new Vector3(acc.LocalTorque.x, acc.LocalTorque.y, acc.LocalTorque.z));
                }
            }

            if (anyForceModifier)
            {
                for (int s = 0; s < SectionCount; s++)
                    Sections[s].FlightCalculateModifiedEntriesOnly(
                        machNumber,
                        reynoldsPerUnitLength,
                        pseudoKnudsenNumber,
                        skinFrictionDrag);
            }
        }

        /// <summary>
        /// Evaluates a live main-thread prediction across all sections in one Burst call.
        /// Returns false (triggering managed fallback) if any part carries an <c>AeroForceModifier</c>
        /// or if <c>DragCurvePseudoReynolds</c> uses a non-clamp wrap mode.
        /// </summary>
        public unsafe bool TryEvaluateLivePrediction(
            float atmDensity,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            float skinFrictionDrag,
            Vector3 worldVel,
            FARCenterQuery center)
        {
            if (EntryCount == 0 || SectionCount == 0 || PartCount == 0)
                return true;

            BurstCurveSegment[] dragPseudoSegs = FARAeroUtil.DragPseudoReynoldsBurstSegments;
            if (dragPseudoSegs == null)
                return false;

            PredictionSlotScratch scratch = SlotScratches[SimThreadContext.Slot];
            scratch.EnsurePartStates(PartCount);
            AeroPredictionPartState[] states = scratch.PartStates;

            for (int p = 0; p < PartCount; p++)
            {
                FARAeroPartModule m = Modules[p];
                if (m == null || m.part == null || m.part.partTransform == null)
                {
                    states[p] = default;
                    continue;
                }

                if (m.AeroForceModifier != null)
                    return false;

                Transform t = m.part.partTransform;
                Quaternion rot = t.rotation;
                Vector3 angVel = m.partLocalAngVel;
                Vector3 com = m.part.CoMOffset;
                states[p] = new AeroPredictionPartState
                {
                    WorldToLocal = ToFloat4x4(t.worldToLocalMatrix),
                    LocalToWorld = ToFloat4x4(t.localToWorldMatrix),
                    Rotation = new quaternion(rot.x, rot.y, rot.z, rot.w),
                    LocalAngVel = new float3(angVel.x, angVel.y, angVel.z),
                    CoMOffset = new float3(com.x, com.y, com.z),
                    Valid = 1
                };
            }

            scratch.EnsureHeaders(SectionCount);
            AeroSectionHeader[] headers = scratch.Headers;
            for (int s = 0; s < SectionCount; s++)
                Sections[s].FillBatchHeader(machNumber, skinFrictionDrag, out headers[s]);

            BurstCurveSegment[] cfMach = FARAeroSection.CrossFlowMachBurstSegments;
            BurstCurveSegment[] cfRe = FARAeroSection.CrossFlowReynoldsBurstSegments;

            AeroPredictionResult res;
            fixed (AeroSectionHeader* hdrPtr = headers)
            fixed (AeroPartSectionEntry* entPtr = Entries)
            fixed (AeroPredictionPartState* partPtr = states)
            fixed (BurstCurveSegment* cfMachPtr = cfMach)
            fixed (BurstCurveSegment* cfRePtr = cfRe)
            fixed (BurstCurveSegment* dragRePtr = dragPseudoSegs)
            {
                AeroSectionBurstKernels.EvaluatePredictionBatch(
                    hdrPtr,
                    entPtr,
                    EntryCount,
                    partPtr,
                    new float3(worldVel.x, worldVel.y, worldVel.z),
                    atmDensity,
                    machNumber,
                    reynoldsPerUnitLength,
                    pseudoKnudsenNumber,
                    cfMachPtr,
                    cfMach.Length,
                    cfRePtr,
                    cfRe.Length,
                    dragRePtr,
                    dragPseudoSegs.Length,
                    out res);
            }

            AddPredictionResult(center, in res);
            return true;
        }

        /// <summary>
        /// Evaluates a frozen snapshot or parallel sweep prediction across all sections in one Burst call.
        /// Thread-safe across all <see cref="SimThreadContext"/> slots without touching Unity transforms.
        /// </summary>
        public unsafe bool TryEvaluateFrozenPrediction(
            float atmDensity,
            float machNumber,
            float reynoldsPerUnitLength,
            float pseudoKnudsenNumber,
            float skinFrictionDrag,
            Vector3 worldVel,
            FARCenterQuery center)
        {
            if (HasForceModifiers || FrozenPartStates == null)
                return false;
            if (EntryCount == 0 || SectionCount == 0 || PartCount == 0)
                return true;

            BurstCurveSegment[] dragPseudoSegs = FARAeroUtil.DragPseudoReynoldsBurstSegments;
            if (dragPseudoSegs == null)
                return false;

            PredictionSlotScratch scratch = SlotScratches[SimThreadContext.Slot];
            scratch.EnsureHeaders(SectionCount);
            AeroSectionHeader[] headers = scratch.Headers;
            for (int s = 0; s < SectionCount; s++)
                Sections[s].FillBatchHeader(machNumber, skinFrictionDrag, out headers[s]);

            BurstCurveSegment[] cfMach = FARAeroSection.CrossFlowMachBurstSegments;
            BurstCurveSegment[] cfRe = FARAeroSection.CrossFlowReynoldsBurstSegments;

            AeroPredictionResult res;
            fixed (AeroSectionHeader* hdrPtr = headers)
            fixed (AeroPartSectionEntry* entPtr = Entries)
            fixed (AeroPredictionPartState* partPtr = FrozenPartStates)
            fixed (BurstCurveSegment* cfMachPtr = cfMach)
            fixed (BurstCurveSegment* cfRePtr = cfRe)
            fixed (BurstCurveSegment* dragRePtr = dragPseudoSegs)
            {
                AeroSectionBurstKernels.EvaluatePredictionBatch(
                    hdrPtr,
                    entPtr,
                    EntryCount,
                    partPtr,
                    new float3(worldVel.x, worldVel.y, worldVel.z),
                    atmDensity,
                    machNumber,
                    reynoldsPerUnitLength,
                    pseudoKnudsenNumber,
                    cfMachPtr,
                    cfMach.Length,
                    cfRePtr,
                    cfRe.Length,
                    dragRePtr,
                    dragPseudoSegs.Length,
                    out res);
            }

            AddPredictionResult(center, in res);
            return true;
        }

        private static void AddPredictionResult(FARCenterQuery center, in AeroPredictionResult res)
        {
            center.force += new Vector3d(res.Force.x, res.Force.y, res.Force.z);
            center.torque += new Vector3d(res.Torque.x, res.Torque.y, res.Torque.z);
            center.pos += new Vector3d(res.Pos.x, res.Pos.y, res.Pos.z);
            center.amount += res.Amount;
        }

        private static AeroPartSectionEntry MakeEntry(int sectionIndex, int partIndex, in FARAeroSection.PartData pd)
        {
            return new AeroPartSectionEntry
            {
                SectionIndex = sectionIndex,
                PartIndex = partIndex,
                DragFactor = pd.dragFactor,
                CentroidPartSpace = new float3(pd.centroidPartSpace.x, pd.centroidPartSpace.y, pd.centroidPartSpace.z),
                XRefVectorPartSpace = new float3(pd.xRefVectorPartSpace.x, pd.xRefVectorPartSpace.y, pd.xRefVectorPartSpace.z),
                NRefVectorPartSpace = new float3(pd.nRefVectorPartSpace.x, pd.nRefVectorPartSpace.y, pd.nRefVectorPartSpace.z),
                AxisPartSpace = new float3(pd.axisPartSpace.x, pd.axisPartSpace.y, pd.axisPartSpace.z),
                SlenderAxisPartSpace = new float3(pd.slenderAxisPartSpace.x, pd.slenderAxisPartSpace.y, pd.slenderAxisPartSpace.z),
                SxPartSpace = new float3(pd.sxPartSpace.x, pd.sxPartSpace.y, pd.sxPartSpace.z),
                SyPartSpace = new float3(pd.syPartSpace.x, pd.syPartSpace.y, pd.syPartSpace.z)
            };
        }

        private static AeroPredictionPartState MakeFrozenPartState(
            in FrozenPartTransform geom,
            Vector3 angularVelocity,
            Vector3 comOffset)
        {
            Quaternion rot = geom.Rotation;
            return new AeroPredictionPartState
            {
                WorldToLocal = ToFloat4x4(geom.WorldToLocal),
                LocalToWorld = ToFloat4x4(geom.LocalToWorld),
                Rotation = new quaternion(rot.x, rot.y, rot.z, rot.w),
                LocalAngVel = new float3(angularVelocity.x, angularVelocity.y, angularVelocity.z),
                CoMOffset = new float3(comOffset.x, comOffset.y, comOffset.z),
                Valid = 1
            };
        }

        private static float4x4 ToFloat4x4(Matrix4x4 m)
        {
            return new float4x4(
                new float4(m.m00, m.m10, m.m20, m.m30),
                new float4(m.m01, m.m11, m.m21, m.m31),
                new float4(m.m02, m.m12, m.m22, m.m32),
                new float4(m.m03, m.m13, m.m23, m.m33));
        }
    }
}
