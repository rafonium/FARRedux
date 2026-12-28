using System;
using System.Collections.Generic;
using System.Linq.Expressions;
using System.Reflection;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    /// <summary>
    /// The slipstream of a vessel's propellers on its wing panels and control surfaces. Each propeller is an actuator
    /// disc (momentum theory): its thrust T over its disc area A speeds the air through it, the far slipstream at
    /// sqrt(V0^2 + 2T/(rho A)) (V0 the airspeed along its axis), building along the axis from half that rise at the disc
    /// (the speed on an actuator disc's axis, vi (1 + d / sqrt(d^2 + R^2)) at d behind it) and narrowing as it speeds up
    /// (the flow through it kept). A panel's share of its planform inside the stream (a grid of points over FAR's
    /// planform) sees the stream's speed added along the axis; the panel's airspeed is the dynamic-pressure-weighted
    /// blend of the two. What it does: a tail in a single-engine propeller's wash keeps its authority and its pitch
    /// damping at taxi, takeoff and hump speeds, where the free stream alone gives it next to none (a floatplane at
    /// 20 mph: about fifteen times the dynamic pressure at full power).
    /// Propellers: AJE's (ModuleEnginesAJEPropeller: its propThrust, kN, and its solver's diameter), at the engine's
    /// thrust transform. No swirl, no mixing of the stream with the air around it (a tail a few diameters behind).
    /// The model options' "Propeller slipstream" (FARDebugValues.propwash) switches it.
    /// </summary>
    internal static class Propwash
    {
        // (the stream is followed this many diameters behind the disc; past that: none)
        public static double MaxDiameters = 8;

        internal struct Disc
        {
            public Vector3 Center, Axis;   // Axis: the thrust's direction (forward); the stream runs to -Axis
            public float Radius, Thrust;   // m, N
        }

        private sealed class PropAccessor
        {
            public Func<object, double> GetThrust;
            public Func<object, double> GetDiam;
            public Func<object, object> GetSolver;
            public Func<object, double> GetSolverDiam;
        }

        private struct PropEngineRef
        {
            public ModuleEngines Engine;
            public PropAccessor Accessor;
        }

        private sealed class VesselCache
        {
            public double Time = double.NaN;
            public int PartCount = -1;
            public readonly List<PropEngineRef> Engines = new List<PropEngineRef>();
            public readonly List<Disc> Discs = new List<Disc>();
        }

        private static readonly Dictionary<Guid, VesselCache> cache = new Dictionary<Guid, VesselCache>();
        private static readonly Dictionary<Type, PropAccessor> types = new Dictionary<Type, PropAccessor>();
        private static readonly Vector3[] corners = new Vector3[4];

        private static void RebuildEngines(Vessel v, VesselCache vc)
        {
            vc.Engines.Clear();
            vc.PartCount = v.parts.Count;
            List<Part> parts = v.parts;
            for (int pi = 0; pi < parts.Count; pi++)
            {
                Part p = parts[pi];
                if (p == null)
                    continue;
                PartModuleList mods = p.Modules;
                for (int mi = 0; mi < mods.Count; mi++)
                {
                    if (!(mods[mi] is ModuleEngines e))
                        continue;
                    PropAccessor acc = Accessor(e.GetType());
                    if (acc != null)
                        vc.Engines.Add(new PropEngineRef { Engine = e, Accessor = acc });
                }
            }
        }

        private static List<Disc> Discs(Vessel v)
        {
            double now = Time.fixedTime;
            if (!cache.TryGetValue(v.id, out VesselCache vc))
            {
                if (cache.Count > 64)
                    cache.Clear();
                vc = new VesselCache();
                cache[v.id] = vc;
            }

            int partCount = v.parts.Count;
            if (vc.PartCount != partCount)
                RebuildEngines(v, vc);

            if (vc.Engines.Count == 0)
            {
                vc.Time = now;
                if (vc.Discs.Count > 0)
                    vc.Discs.Clear();
                return vc.Discs;
            }

            if (vc.Time == now)
                return vc.Discs;

            vc.Time = now;
            List<Disc> list = vc.Discs;
            list.Clear();
            for (int i = 0; i < vc.Engines.Count; i++)
            {
                PropEngineRef entry = vc.Engines[i];
                ModuleEngines e = entry.Engine;
                if (e == null)
                {
                    RebuildEngines(v, vc);
                    list.Clear();
                    i = -1;
                    continue;
                }
                if (!e.EngineIgnited || e.thrustTransforms == null || e.thrustTransforms.Count == 0)
                    continue;

                PropAccessor acc = entry.Accessor;
                double thrust = acc.GetThrust(e) * 1000.0;
                double diam = acc.GetDiam != null ? acc.GetDiam(e) : -1.0;
                if (!(diam > 0) && acc.GetSolver != null && acc.GetSolverDiam != null)
                {
                    object solver = acc.GetSolver(e);
                    if (solver != null)
                        diam = acc.GetSolverDiam(solver);
                }
                if (!(thrust > 0) || !(diam > 0))
                    continue;
                Transform t = e.thrustTransforms[0];
                list.Add(new Disc { Center = t.position, Axis = -t.forward, Radius = (float)(diam / 2), Thrust = (float)thrust });
            }
            return list;
        }

        private static Func<object, double> CompileDoubleFieldGetter(FieldInfo field)
        {
            if (field == null)
                return null;
            try
            {
                ParameterExpression p = Expression.Parameter(typeof(object), "o");
                MemberExpression access = Expression.Field(Expression.Convert(p, field.DeclaringType), field);
                Expression toDouble = field.FieldType == typeof(double) ? (Expression)access : Expression.Convert(access, typeof(double));
                return Expression.Lambda<Func<object, double>>(toDouble, p).Compile();
            }
            catch
            {
                return o => Convert.ToDouble(field.GetValue(o));
            }
        }

        private static Func<object, object> CompileObjectFieldGetter(FieldInfo field)
        {
            if (field == null)
                return null;
            try
            {
                ParameterExpression p = Expression.Parameter(typeof(object), "o");
                MemberExpression access = Expression.Field(Expression.Convert(p, field.DeclaringType), field);
                return Expression.Lambda<Func<object, object>>(Expression.Convert(access, typeof(object)), p).Compile();
            }
            catch
            {
                return o => field.GetValue(o);
            }
        }

        private static Func<object, double> CompileDoubleMethodGetter(MethodInfo method)
        {
            if (method == null)
                return null;
            try
            {
                ParameterExpression p = Expression.Parameter(typeof(object), "o");
                MethodCallExpression call = Expression.Call(Expression.Convert(p, method.DeclaringType), method);
                Expression toDouble = method.ReturnType == typeof(double) ? (Expression)call : Expression.Convert(call, typeof(double));
                return Expression.Lambda<Func<object, double>>(toDouble, p).Compile();
            }
            catch
            {
                return o => Convert.ToDouble(method.Invoke(o, null));
            }
        }

        private static PropAccessor Accessor(Type t)
        {
            if (types.TryGetValue(t, out PropAccessor acc))
                return acc;
            const BindingFlags all = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;
            if (t.Name == "ModuleEnginesAJEPropeller")
            {
                FieldInfo thrust = t.GetField("propThrust", all);
                if (thrust != null)
                {
                    FieldInfo diam = t.GetField("propDiam", all);
                    FieldInfo solver = null;
                    for (Type b = t; b != null && solver == null; b = b.BaseType)
                        solver = b.GetField("solverProp", all | BindingFlags.DeclaredOnly);
                    MethodInfo getDiam = solver?.FieldType.GetMethod("GetDiameter", BindingFlags.Instance | BindingFlags.Public);
                    acc = new PropAccessor
                    {
                        GetThrust = CompileDoubleFieldGetter(thrust),
                        GetDiam = CompileDoubleFieldGetter(diam),
                        GetSolver = CompileObjectFieldGetter(solver),
                        GetSolverDiam = CompileDoubleMethodGetter(getDiam)
                    };
                }
            }
            types[t] = acc;
            return acc;
        }

        /// <summary>
        /// The airspeed a wing panel sees (its velocity through the air, as FAR's wing model takes it) with the vessel's
        /// propellers' slipstreams on its planform; the velocity as it is with none reaching it.
        /// </summary>
        public static Vector3d Apply(ferram4.FARWingAerodynamicModel w, Vessel v, Vector3d velocity, double rho)
        {
            if (!FARDebugValues.propwash || v == null || rho <= 0)
                return velocity;
            List<Disc> discs = Discs(v);
            if (discs.Count == 0)
                return velocity;
            w.PlanformCorners(corners);
            return Apply(corners, discs, velocity, rho);
        }

        /// <summary>
        /// The airspeed over a planform (corners: leading edge root, trailing edge root, trailing edge tip, leading edge
        /// tip) with the discs' slipstreams on it: its square over the velocity's is the planform's mean dynamic pressure
        /// over the free stream's (the unit tests' PropwashTests check it against NACA WR L-411's tail surveys).
        /// </summary>
        internal static Vector3d Apply(Vector3[] corners, List<Disc> discs, Vector3d velocity, double rho)
        {
            // a 4 x 3 grid over the planform (span by chord), each point the middle of its cell
            const int ns = 4, nc = 3;
            double q0 = velocity.sqrMagnitude, qSum = 0;
            Vector3d vSum = Vector3d.zero;
            for (int i = 0; i < ns; i++)
            {
                float s = (i + 0.5f) / ns;
                Vector3 le = Vector3.Lerp(corners[0], corners[3], s), te = Vector3.Lerp(corners[1], corners[2], s);
                for (int j = 0; j < nc; j++)
                {
                    Vector3 pt = Vector3.Lerp(le, te, (j + 0.5f) / nc);
                    Vector3d vp = velocity;
                    foreach (Disc d in discs)
                    {
                        Vector3 r = pt - d.Center;
                        float behind = -Vector3.Dot(r, d.Axis);
                        if (behind <= 0 || behind > MaxDiameters * 2 * d.Radius)
                            continue;
                        double v0 = Math.Max(0, Vector3d.Dot(velocity, d.Axis));
                        double area = Math.PI * d.Radius * d.Radius;
                        double vFar = Math.Sqrt(v0 * v0 + 2 * d.Thrust / (rho * area));
                        double vi = (vFar - v0) / 2;
                        double rise = vi * (1 + behind / Math.Sqrt(behind * behind + d.Radius * d.Radius));
                        double radius = d.Radius * Math.Sqrt((v0 + vi) / Math.Max(1e-3, v0 + rise));
                        if ((r + d.Axis * behind).magnitude > radius)
                            continue;
                        vp += (Vector3d)d.Axis * rise;
                    }
                    vSum += vp;
                    qSum += vp.sqrMagnitude;
                }
            }
            int n = ns * nc;
            if (Math.Abs(qSum / n - q0) < 1e-6 * Math.Max(1, q0))
                return velocity;
            // the points' mean direction, at the speed of their mean dynamic pressure
            Vector3d dir = vSum / n;
            double mag = dir.magnitude;
            return mag > 1e-6 ? dir * (Math.Sqrt(qSum / n) / mag) : velocity;
        }
    }
}
