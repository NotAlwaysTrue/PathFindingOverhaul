using Barotrauma;
using Clipper2Lib;
using FarseerPhysics;
using FarseerPhysics.Collision.Shapes;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal readonly record struct Portal(Vector2 A, Vector2 B)
{
    internal Vector2 Middle => (A + B) * 0.5f;
    internal Portal Offset(Vector2 v) => new(A + v, B + v);

    internal bool TryIntersect(Vector2 start, Vector2 end, out Vector2 point)
    {
        point = default;
        Vector2 edge = B - A, direction = end - start, offset = start - A;
        float denominator = MeshMath.Cross(edge, direction);
        if (Math.Abs(denominator) < 0.001f) { return false; }
        float alongEdge = MeshMath.Cross(offset, direction) / denominator;
        float alongRoute = MeshMath.Cross(offset, edge) / denominator;
        if (alongEdge <= 0 || alongEdge >= 1 || alongRoute <= 0 || alongRoute >= 1) { return false; }
        point = A + edge * alongEdge;
        return true;
    }
}

/// <summary>Movement, support and spatial frame of a navigation mesh sample.</summary>
[Flags]
public enum NavTag : ushort
{
    None = 0,
    Walk = 1,
    Climb = 2,
    Swim = 4,
    Floor = 8,
    Platform = 16,
    Stairs = 32,
    // Frame tags describe the mesh that owns the face. Moving shells can
    // overlap a sea tile without changing the tile's baked geometry.
    Sea = 64,
    Exterior = 128,
    Terrain = 256
}

internal sealed class Face
{
    internal readonly NavTag Tags;
    internal NavTag Movement => Tags & (NavTag.Walk | NavTag.Climb | NavTag.Swim);
    internal bool Has(NavTag tags) => (Tags & tags) == tags;
    // Clearance and steering still need one posture. Keep the underlying
    // supports even where the waterline or a ladder crosses a walking band.
    internal NavAction Mode => Posture(Tags);
    internal static NavAction Posture(NavTag tags) => (tags & NavTag.Swim) != 0 ? NavAction.Swim :
        (tags & NavTag.Walk) != 0 ? NavAction.Walk : NavAction.Climb;
    internal Crossing[]? StaticExits;
    internal FloorCondition[]? Floor { get; init; }
    internal bool Supported(Character? actor)
    {
        if (Floor == null) { return true; }
        foreach (var condition in Floor) { if (condition.Carries(actor)) { return true; } }
        return false;
    }
    internal bool Allows(in AgentShape shape) => Allows(
        Floor == null || Supported(shape.Actor) ? Tags : Tags & ~NavTag.Walk,shape);
    internal static bool Allows(NavTag tags, in AgentShape shape) => (tags & NavTag.Swim) != 0 ||
        shape.Walk && (tags & NavTag.Walk) != 0 || shape.Climb && (tags & NavTag.Climb) != 0;
    internal FaceIsland Island = null!;
    internal readonly Region Region;
    internal readonly Vector2[] Vertices;
    internal readonly Vector2 Center;
    internal readonly List<(Face Face, Portal Edge)> Neighbors = new(3);

    internal Face(Region region, Vector2 a, Vector2 b, Vector2 c, NavTag tags)
    {
        Tags = tags;
        Region = region;
        Vertices = MeshMath.Cross(b - a, c - a) > 0 ? [a, b, c] : [a, c, b];
        Center = (a + b + c) / 3;
    }

    internal Vector2 Closest(Vector2 p)
    {
        float distance = float.PositiveInfinity;
        Vector2 closest = p;
        bool inside = true;
        for (int i = 0; i < 3; i++)
        {
            Vector2 a = Vertices[i], b = Vertices[(i + 1) % 3];
            inside &= MeshMath.Cross(b - a, p - a) >= -0.01f;
            Vector2 q = MeshMath.Closest(a, b, p);
            float d = Vector2.DistanceSquared(q, p);
            if (d < distance) { distance = d; closest = q; }
        }
        return inside ? p : closest;
    }

    internal bool Clip(Vector2 p, Vector2 q, out float start, out float end)
    {
        start = 0; end = 1;
        for (int i = 0; i < 3; i++)
        {
            var v = Vertices[i]; var side = Vertices[(i + 1) % 3] - v;
            float d = MeshMath.Cross(side,p-v), delta = MeshMath.Cross(side,q-p);
            if (Math.Abs(delta) < 0.0001f) { if (d < -0.01f) { return false; } }
            else if (delta > 0) { start = Math.Max(start,-d/delta); }
            else { end = Math.Min(end,-d/delta); }
            if (end < start) { return false; }
        }
        return true;
    }
}

internal sealed class FaceIsland
{
    internal readonly List<Face> Faces = new();
#if DEBUG
    internal bool Reachable;
#endif
}

internal static class MeshMath
{
    internal static IEnumerable<(Body Body, PolygonShape Polygon)> SolidPolygons(Structure structure)
    {
        if (structure.Bodies == null) { yield break; }
        foreach (var body in structure.Bodies)
        {
            if (!body.Enabled) { continue; }
            foreach (var fixture in body.FixtureList)
            {
                if (!fixture.IsSensor && fixture.Shape is PolygonShape polygon) { yield return (body,polygon); }
            }
        }
    }

    internal static Vector2[] WorldVertices(Body body, PolygonShape polygon)
    {
        var vertices = new Vector2[polygon.Vertices.Count];
        for (int i = 0; i < vertices.Length; i++)
        { vertices[i] = ConvertUnits.ToDisplayUnits(body.GetWorldPoint(polygon.Vertices[i])); }
        return vertices;
    }

    // Only endpoints may need extra tolerance for rounded waypoints.
    internal static bool CoversSegment(List<(float Start, float End)> intervals, float endpointTolerance = 0.00001f)
    {
        intervals.Sort();
        float covered = 0;
        foreach (var (start, end) in intervals)
        {
            if (start > covered + (covered == 0 ? endpointTolerance : 0.00001f)) { return false; }
            covered = Math.Max(covered, end);
            if (covered >= 1 - endpointTolerance) { return true; }
        }
        return false;
    }

    internal static float Cross(Vector2 a, Vector2 b) => a.X * b.Y - a.Y * b.X;
    internal static Vector2 Closest(Vector2 a, Vector2 b, Vector2 p)
    {
        Vector2 edge = b - a;
        return a + edge * Math.Clamp(Vector2.Dot(p - a, edge) / Math.Max(edge.LengthSquared(), 0.0001f), 0, 1);
    }

    internal static Vector2 Vec(Point64 p) => new(p.X, p.Y);
    internal static Point64 Pt(Vector2 v) => new((long)Math.Round(v.X), (long)Math.Round(v.Y));
    internal static Path64 Box(float left, float bottom, float right, float top)
        => left >= right || bottom >= top ? [] :
            [Pt(new(left, bottom)), Pt(new(right, bottom)), Pt(new(right, top)), Pt(new(left, top))];

    // Minkowski sum of a convex collision fixture and the reflected agent footprint.
    internal static Path64 Expand(IEnumerable<Vector2> vertices, Vector2 lo, Vector2 hi)
    {
        var points = vertices.SelectMany(p => new[] {p - lo, p - hi,
            p - new Vector2(lo.X, hi.Y), p - new Vector2(hi.X, lo.Y)})
            .Select(Pt).Distinct().OrderBy(p => p.X).ThenBy(p => p.Y).ToArray();
        if (points.Length < 3) { return []; }
        var hull = new Path64();
        void Push(Point64 p, int stop)
        {
            while (hull.Count >= stop + 2 && Cross(Vec(hull[^1]) - Vec(hull[^2]), Vec(p) - Vec(hull[^1])) <= 0)
            { hull.RemoveAt(hull.Count - 1); }
            hull.Add(p);
        }
        foreach (var point in points) { Push(point, 0); }
        int pivot = hull.Count - 1;
        for (int i = points.Length - 2; i >= 0; i--) { Push(points[i], pivot); }
        hull.RemoveAt(hull.Count - 1);
        return hull;
    }

    internal static bool Overlap(Portal p, Portal q, out Portal shared)
    {
        shared = default;
        Vector2 delta = p.B - p.A;
        float length = delta.Length();
        if (length < 1) { return false; }
        Vector2 dir = delta / length;
        if (Math.Abs(Cross(dir, q.A - p.A)) > 0.51f || Math.Abs(Cross(dir, q.B - p.A)) > 0.51f) { return false; }
        float a = Vector2.Dot(dir, q.A - p.A), b = Vector2.Dot(dir, q.B - p.A);
        float start = Math.Max(0, Math.Min(a, b)), end = Math.Min(length, Math.Max(a, b));
        if (end - start < 1) { return false; }
        shared = new(p.A + start * dir, p.A + end * dir);
        return true;
    }

    // String-pull an oriented triangle corridor. Portals are in a single coordinate frame.
    internal static void Funnel(Vector2 start, List<Portal> edges, Vector2 end, List<Vector2> corners)
    {
        corners.Clear();
        Vector2 apex = start, left = start, right = start;
        int li = 0, ri = 0;
        for (int i = 0; i <= edges.Count; i++)
        {
            var edge = i == edges.Count ? new Portal(end, end) : edges[i];
            if (Cross(right - apex, edge.B - apex) >= 0)
            {
                if (right == apex || Cross(left - apex, edge.B - apex) < 0) { right = edge.B; ri = i; }
                else { corners.Add(left); apex = left; right = left; i = li; ri = li; continue; }
            }
            if (Cross(left - apex, edge.A - apex) <= 0)
            {
                if (left == apex || Cross(right - apex, edge.A - apex) > 0) { left = edge.A; li = i; }
                else { corners.Add(right); apex = right; left = right; i = ri; li = ri; }
            }
        }
        corners.Add(end);
    }
}
