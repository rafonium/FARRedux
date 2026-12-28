/*
Ferram Aerospace Research v0.17.0.0 "Maxwell"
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
using FerramAerospaceResearch.FARThreading;
using FerramAerospaceResearch.Geometry.Voxel;
using Unity.Mathematics;
using UnityEngine;

namespace FerramAerospaceResearch.FARPartGeometry
{
    public class GeometryMesh
    {
        public readonly Vector3[] vertices;
        private readonly Vector3[] meshLocalVerts;
        internal Vector3[] MeshLocalVerts => meshLocalVerts;
        public readonly int[] triangles;
        public readonly Transform meshTransform;
        public readonly Transform partTransform;
        public readonly Part part;
        private readonly GeometryPartModule module;
        public readonly bool isSkinned;
        public readonly Bounds meshLocalBounds;

        public readonly int invertXYZ;

        /// <summary> cache activity state of gameobject locally as we cannot access it from other threads </summary>
        public readonly bool gameObjectActiveInHierarchy;

        public Matrix4x4 thisToVesselMatrix;
        public Matrix4x4 meshLocalToWorld;
        public Matrix4x4 meshLocalToPart;
        // in flight, the mesh into the vessel frame through its part's as-built place on the root part (orgPos, orgRot),
        // not the part's live, flexing transform (FARDebugValues.rigidVoxelPose); asBuiltValid when it was found
        public Matrix4x4 meshLocalToVesselAsBuilt;
        public bool asBuiltValid;
        public Bounds bounds;
        public bool valid;

        public GeometryMesh(
            MeshData meshData,
            Transform meshTransform,
            Matrix4x4 worldToVesselMatrix,
            GeometryPartModule module
        )
        {
            this.module = module;
            part = module.part;
            meshLocalVerts = meshData.vertices;
            triangles = meshData.triangles;
            isSkinned = meshData.isSkinned;
            Bounds meshBounds = meshData.bounds;

            vertices = new Vector3[meshLocalVerts.Length];
            this.meshTransform = meshTransform;
            partTransform = part.transform;
            UpdateLocalToWorldMatrix();
            thisToVesselMatrix = FARDebugValues.rigidVoxelPose && asBuiltValid
                                     ? meshLocalToVesselAsBuilt
                                     : worldToVesselMatrix * meshLocalToWorld;

            TransformVerticesBurst(thisToVesselMatrix, out _, out _, out bool hasInvalid);
            if (hasInvalid)
                ThreadSafeDebugLogger.Error("Mesh error in " + module.part.partInfo.title);

            gameObjectActiveInHierarchy = meshTransform.gameObject.activeInHierarchy;

            meshLocalBounds = meshBounds;
            bounds = TransformBounds(meshBounds, thisToVesselMatrix);

            float tmpTestBounds = bounds.center.x +
                                  bounds.center.y +
                                  bounds.center.z +
                                  bounds.extents.x +
                                  bounds.extents.y +
                                  bounds.extents.z;
            if (float.IsNaN(tmpTestBounds) || float.IsInfinity(tmpTestBounds))
            {
                ThreadSafeDebugLogger.Error("Bounds error in " + module.part.partInfo.title);
                valid = false;
            }
            else
            {
                valid = true;
            }

            if (!module.part.isMirrored)
                invertXYZ = 1;
            else
                invertXYZ = -1;
        }

        public bool TrySetThisToVesselMatrixForTransform()
        {
            if (meshTransform == null)
                return false;
            lock (this)
            {
                UpdateLocalToWorldMatrix();
            }

            return true;
        }

        internal bool TrySetThisToVesselMatrixForTransform(bool hasRootOrgInv, in Matrix4x4 rootOrgInv, in Matrix4x4 partOrgMat)
        {
            if (meshTransform == null)
                return false;
            lock (this)
            {
                meshLocalToWorld = !isSkinned
                                       ? meshTransform.localToWorldMatrix
                                       : Matrix4x4.TRS(meshTransform.position, meshTransform.rotation, Vector3.one);
                meshLocalToPart = partTransform.worldToLocalMatrix * meshLocalToWorld;
                if (hasRootOrgInv)
                {
                    meshLocalToVesselAsBuilt = rootOrgInv * partOrgMat * meshLocalToPart;
                    asBuiltValid = true;
                }
                else
                {
                    asBuiltValid = false;
                }
            }

            return true;
        }

        private unsafe void TransformVerticesBurst(Matrix4x4 matrix, out Vector3 low, out Vector3 high, out bool hasInvalid)
        {
            int count = vertices.Length;
            if (count == 0)
            {
                low = Vector3.one * float.PositiveInfinity;
                high = Vector3.one * float.NegativeInfinity;
                hasInvalid = false;
                return;
            }

            float4x4 mat = matrix;
            fixed (Vector3* srcPtr = meshLocalVerts)
            fixed (Vector3* dstPtr = vertices)
            {
                VoxelBurstKernels.TransformBasis(
                    (float3*)srcPtr, (float3*)dstPtr, count, ref mat,
                    out float3 lo, out float3 hi, out hasInvalid);
                low = lo;
                high = hi;
            }
        }

        private void UpdateLocalToWorldMatrix()
        {
            meshLocalToWorld = !isSkinned
                                   ? meshTransform.localToWorldMatrix
                                   : Matrix4x4.TRS(meshTransform.position, meshTransform.rotation, Vector3.one);
            meshLocalToPart = partTransform.worldToLocalMatrix * meshLocalToWorld;
            // the part's as-built place relative to the root's (the vessel frame is the root part's): the mesh's own
            // pose in its part (an animation, a gear leg) stays live, the joints' flex between the parts does not
            asBuiltValid = false;
            Part root = HighLogic.LoadedSceneIsFlight ? part?.vessel?.rootPart : null;
            if (root != null)
            {
                Matrix4x4 rootOrg = Matrix4x4.TRS(root.orgPos, root.orgRot, Vector3.one);
                Matrix4x4 partOrg = Matrix4x4.TRS(part.orgPos, part.orgRot, Vector3.one);
                meshLocalToVesselAsBuilt = rootOrg.inverse * partOrg * meshLocalToPart;
                asBuiltValid = true;
            }
        }

        public void TransformBasis(Matrix4x4 newThisToVesselMatrix)
        {
            try
            {
                // ReSharper disable once InconsistentlySynchronizedField
                Matrix4x4 tempMatrix = FARDebugValues.rigidVoxelPose && asBuiltValid
                                           ? meshLocalToVesselAsBuilt
                                           : newThisToVesselMatrix * meshLocalToWorld;

                TransformVerticesBurst(tempMatrix, out Vector3 low, out Vector3 high, out bool hasInvalid);
                if (hasInvalid)
                {
                    ThreadSafeDebugLogger.Error("Transform error in " + module.part.partInfo.title);
                    valid = false;
                }
                else
                {
                    valid = true;
                }

                bounds = new Bounds(0.5f * (high + low), high - low);
            }
            catch (Exception e)
            {
                FARLogger.Exception(e);
            }
            finally
            {
                module.DecrementMeshesToUpdate();
            }
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public void MultithreadTransformBasis(object newThisToVesselMatrixObj)
        // {
        //     lock (this)
        //     {
        //         TransformBasis((Matrix4x4)newThisToVesselMatrixObj);
        //     }
        // }

        public static Bounds TransformBounds(Bounds oldBounds, Matrix4x4 matrix)
        {
            Vector3 center = oldBounds.center;
            Vector3 extents = oldBounds.extents;

            Vector3 lower = Vector3.one * float.PositiveInfinity;
            Vector3 upper = Vector3.one * float.NegativeInfinity;

            TransformedPointBounds(matrix, center, +extents.x, +extents.y, +extents.z, ref lower, ref upper);
            TransformedPointBounds(matrix, center, +extents.x, +extents.y, -extents.z, ref lower, ref upper);
            TransformedPointBounds(matrix, center, +extents.x, -extents.y, -extents.z, ref lower, ref upper);
            TransformedPointBounds(matrix, center, +extents.x, -extents.y, +extents.z, ref lower, ref upper);
            TransformedPointBounds(matrix, center, -extents.x, -extents.y, +extents.z, ref lower, ref upper);
            TransformedPointBounds(matrix, center, -extents.x, -extents.y, -extents.z, ref lower, ref upper);
            TransformedPointBounds(matrix, center, -extents.x, +extents.y, -extents.z, ref lower, ref upper);
            TransformedPointBounds(matrix, center, -extents.x, +extents.y, +extents.z, ref lower, ref upper);

            return new Bounds((lower + upper) * 0.5f, upper - lower);
        }

        private static void TransformedPointBounds(
            Matrix4x4 matrix,
            Vector3 center,
            float extX,
            float extY,
            float extZ,
            ref Vector3 lower,
            ref Vector3 upper
        )
        {
            var boundPt = new Vector3(center.x + extX, center.y + extY, center.z + extZ);
            boundPt = matrix.MultiplyPoint3x4(boundPt);
            lower = Vector3.Min(lower, boundPt);
            upper = Vector3.Max(upper, boundPt);
        }
    }
}
