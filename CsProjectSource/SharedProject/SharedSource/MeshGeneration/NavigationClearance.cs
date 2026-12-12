using Barotrauma;
using Barotrauma.Items.Components;
using Clipper2Lib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal sealed partial class Region
{
    // Convex fixture contours in the same frame as RawFaces. Keep physical
    // obstacles separate from triangle edges (a floor band is not a wall).
    private readonly record struct Obstacle(Vector2[] Points, Vector2 Min, Vector2 Max,
        SelectiveColliderComponent? Selective);
    private List<Obstacle>? obstacles;
    [ThreadStatic] private static List<(float Start, float End)>? blockedIntervals;

    internal void AddObstacle(Path64 contour, SelectiveColliderComponent? selective = null)
    {
        if (contour.Count < 3) { return; }
        var points = new Vector2[contour.Count];
        Vector2 min = new(float.PositiveInfinity), max = new(float.NegativeInfinity);
        for (int i = 0; i < points.Length; i++)
        {
            var point = points[i] = MeshMath.Vec(contour[i]) + bakeOffset;
            min = Vector2.Min(min,point);
            max = Vector2.Max(max,point);
        }
        (obstacles ??= []).Add(new(points,min,max,selective));
    }

    private AgentShape Footprint(AgentShape shape, Vector2 a, Vector2 b, NavAction? mode)
    {
        if (Key.Surface is { } surface && (!surface.Body.FixedRotation || surface.Body.Rotation != 0))
        {
            int radius = (int)Math.Ceiling(Math.Max(shape.Low.Length(),shape.High.Length()));
            return shape with { Left = -radius, Bottom = -radius, Right = radius, Top = radius };
        }
        if (Key.Hull == null) { return shape; }
        if (mode == NavAction.Swim || QueryPolicy.BelowWater(this,a) || QueryPolicy.BelowWater(this,b))
        { return shape with { Crouches = false }; }
        var half = shape.Crouches ? new Point(shape.Crouch.HalfWidth,shape.Crouch.HalfHeight) : shape.GroundedHalfSize;
        return half == default ? shape : shape with
        { Left = -half.X, Bottom = -half.Y, Right = half.X, Top = half.Y, Crouches = false };
    }

    internal bool Blocked(Vector2 a, Vector2 b, AgentShape shape, NavAction? mode = null,
        List<(float Start,float End)>? spans = null)
    {
        shape = Footprint(shape,a,b,mode);
        if (Key.IsOcean) { return NavigationWorld.Instance.OceanClearanceBlocked(a,b,shape,spans); }
        return HitsObstacle(ToLocal(a),ToLocal(b),shape,spans);
    }

    internal bool HitsObstacle(Vector2 a, Vector2 b, AgentShape shape, List<(float Start,float End)>? spans)
    {
        if (obstacles == null) { return false; }
        var min = Vector2.Min(a,b) + shape.Low;
        var max = Vector2.Max(a,b) + shape.High;
        bool hit = false;
        foreach (var obstacle in obstacles)
        {
            if (obstacle.Max.X <= min.X || obstacle.Min.X >= max.X ||
                obstacle.Max.Y <= min.Y || obstacle.Min.Y >= max.Y) { continue; }
            if (obstacle.Selective is { } gate && (gate.Item.Removed || !gate.ColliderEnabled ||
                gate.SpeciesAllowedToPass.Contains(shape.Species) ||
                shape.Carried && gate.AllowPassingIfSelectedByAnotherCharacter)) { continue; }
            if (!ExteriorObstacles.SweptBoxIntersects(obstacle.Points,a,b,shape,out var interval,0.01f)) { continue; }
            if (spans == null) { return true; }
            spans.Add(interval);
            hit = true;
        }
        return hit;
    }

    // Subtract the intervals occupied by the swept box. A single point-mesh
    // portal can have several disjoint usable spans. Never mutate the portal.
    internal void ClearParts(Portal edge, AgentShape shape, NavAction mode, List<Portal> result, Face? other = null, Vector2 offset = default)
    {
        result.Clear();
        var spans = blockedIntervals ??= [];
        spans.Clear();
        Blocked(edge.A,edge.B,shape,mode,spans);
        if (other != null && (other.Region != this || other.Mode != mode || offset != Vector2.Zero))
        {
            other.Region.Blocked(edge.A+offset,edge.B+offset,shape,other.Mode,spans);
            if (offset != Vector2.Zero && other.Region.Key.Frame == Key.Frame)
            { other.Region.Blocked(edge.A,edge.B,shape,other.Mode,spans); }
        }
        if (spans.Count == 0) { result.Add(edge); return; }
        spans.Sort();
        float start = 0;
        float inset = 0.02f / Math.Max(0.02f,Vector2.Distance(edge.A,edge.B));
        foreach (var span in spans)
        {
            float end = span.Start - inset;
            if (start < end) { result.Add(new(Vector2.Lerp(edge.A,edge.B,start),Vector2.Lerp(edge.A,edge.B,end))); }
            start = Math.Max(start,span.End + inset);
            if (start >= 1) { return; }
        }
        result.Add(new(Vector2.Lerp(edge.A,edge.B,start),edge.B));
    }

    // The closest point on a triangle can hug a solid. Search along the
    // triangle toward its vertices and edges before rejecting the whole face.
    internal (Face? Face, Vector2 Point) ProjectFor(AgentShape shape, Vector2 world, float range,
        Func<Face,Vector2,bool> allowed, Func<Vector2,float>? preference = null)
    {
        var local = ToLocal(world);
        Face? best = null;
        Vector2 result = default;
        float score = float.PositiveInfinity;
        List<Portal>? parts = null;
        foreach (var face in RawFaces)
        {
            if (!face.Allows(shape)) { continue; }
            var point = ToWorld(face.Closest(local));
            float distance = Vector2.DistanceSquared(point,world);
            if (distance > range * range || distance > score) { continue; }
            if (!Blocked(point,point,shape,face.Mode))
            {
                Consider(face,point);
                if (score < 0.001f && face.Mode != NavAction.Crouch) { break; }
                continue;
            }
            parts ??= [];
            for (int i = 0; i < 3; i++)
            {
                var vertex = ToWorld(face.Vertices[i]);
                ClearParts(new(point,vertex),shape,face.Mode,parts);
                foreach (var part in parts) { Consider(face,part.A); }
                ClearParts(new(vertex,ToWorld(face.Vertices[(i+1)%3])),shape,face.Mode,parts);
                foreach (var part in parts) { Consider(face,MeshMath.Closest(part.A,part.B,world)); }
            }
        }
        return (best,result);

        void Consider(Face face, Vector2 candidate)
        {
            float d = Vector2.DistanceSquared(candidate,world);
            if (d > range * range) { return; }
            float cost = d + (preference?.Invoke(candidate) ?? 0);
            if (cost > score || cost == score && face.Mode == NavAction.Crouch && best != null ||
                !allowed(face,candidate)) { return; }
            score = cost;
            best = face;
            result = candidate;
        }
    }
}

internal sealed partial class NavigationWorld
{
    // Include adjacent tiles touched by the footprint, even when the center
    // never leaves the current triangle. This lookup cannot request a build.
    internal bool OceanClearanceBlocked(Vector2 a, Vector2 b, AgentShape shape, List<(float Start,float End)>? spans,
        bool checkBakedHull = false)
    {
        if (!frozen || !checkBakedHull && !shape.Character && bakedHelms.Contains(shape) ||
            shape.Low == Vector2.Zero && shape.High == Vector2.Zero)
        { return false; }
        var lo = RegionKey.Ocean(Vector2.Min(a,b) + shape.Low);
        var hi = RegionKey.Ocean(Vector2.Max(a,b) + shape.High);
        bool hit = false;
        if (level != null)
        {
            float bottom = level.BottomPos - shape.Bottom, top = level.Size.Y - shape.Top;
            float low = Math.Min(a.Y,b.Y), high = Math.Max(a.Y,b.Y);
            if (low < bottom || high > top)
            {
                if (spans == null) { return true; }
                hit = true;
                if (high < bottom || low > top || top < bottom) { spans.Add((0,1)); return true; }
                if (low < bottom)
                {
                    float t = (bottom - a.Y) / (b.Y - a.Y);
                    spans.Add(a.Y < bottom ? (0,t) : (t,1));
                }
                if (high > top)
                {
                    float t = (top - a.Y) / (b.Y - a.Y);
                    spans.Add(a.Y > top ? (0,t) : (t,1));
                }
            }
        }
        if (SeaBounds is not TileBounds bounds) { return hit; }
        for (int x = Math.Max(lo.X,bounds.Left); x <= Math.Min(hi.X,bounds.Right); x++)
        {
            for (int y = Math.Max(lo.Y,bounds.Bottom); y <= Math.Min(hi.Y,bounds.Top); y++)
            {
                if (!regions.TryGetValue((new(null,x,y),MinimumCharacterShape),out var tile) ||
                    !tile.Mesh.HitsObstacle(a,b,shape,spans)) { continue; }
                if (spans == null) { return true; }
                hit = true;
            }
        }
        return hit;
    }
}
