using Barotrauma;
using Barotrauma.Items.Components;
using Clipper2Lib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class Region
{
    // Convex fixture contours in the same frame as RawFaces. Keep physical
    // obstacles separate from triangle edges (a floor band is not a wall).
    private readonly record struct Obstacle(Vector2[] Points, Vector2 Min, Vector2 Max,
        SelectiveColliderComponent? Selective, bool Wall = false, Item? Breakable = null);
    private List<Obstacle>? obstacles;
    [ThreadStatic] private static List<(float Start, float End)>? blockedIntervals;

    internal void AddObstacle(Path64 contour, SelectiveColliderComponent? selective = null, bool wall = false,
        Item? breakable = null)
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
        (obstacles ??= []).Add(new(points,min,max,selective,wall,breakable));
    }

    private AgentShape Footprint(AgentShape shape, Vector2 a, Vector2 b, NavAction? mode, out bool grounded)
    {
        grounded = false;
        if (Key.Surface is { } surface && (!surface.Body.FixedRotation || surface.Body.Rotation != 0))
        {
            int radius = (int)Math.Ceiling(Math.Max(shape.Low.Length(),shape.High.Length()));
            return shape with { Left = -radius, Bottom = -radius, Right = radius, Top = radius };
        }
        if (Key.Hull == null) { return shape; }
        // Only the vertical part of a pet's route uses its upright capsule.
        // Both walking landings still have to fit the full grounded length.
        if (mode == NavAction.Climb && (shape.PetInterior || shape.PetDrop) && shape.GroundedHalfSize.X > shape.Right)
        { return shape; }
        if (mode == NavAction.Swim ||
            (QueryPolicy.BelowWater(this,a) || QueryPolicy.BelowWater(this,b)) &&
            !(mode == NavAction.Walk && shape.SwimsAlongDeck))
        { return shape with { Crouches = false }; }
        grounded = shape.WalkOffset == WalkOffset && mode is null or NavAction.Walk or NavAction.Crouch;
        var half = shape.Crouches ? new Point(shape.Crouch.HalfWidth,shape.Crouch.HalfHeight) : shape.GroundedHalfSize;
        return half == default ? shape : shape with
        { Left = -half.X, Bottom = -half.Y, Right = half.X, Top = half.Y, Crouches = false };
    }

    internal bool Blocked(Vector2 a, Vector2 b, AgentShape shape, NavAction? mode = null,
        List<(float Start,float End)>? spans = null)
    {
        shape = Footprint(shape,a,b,mode,out bool grounded);
        if (Key.IsOcean) { return NavigationWorld.Instance.OceanClearanceBlocked(a,b,shape,spans); }
        a = ToLocal(a);
        b = ToLocal(b);
        bool capsule = grounded && Restricted && CanCompress(shape);
        bool hit = HitsObstacle(a,b,shape,spans,capsule);
        if (grounded && restricted != null && !capsule && shape.Right > 0)
        {
            foreach (var ramp in restricted)
            {
                if (!ExteriorObstacles.SweepBounds(ramp.Extension,a,b,default,out var cut,0.01f)) { continue; }
                if (spans == null) { return true; }
                spans.Add(cut);
                hit = true;
            }
        }
        if (!grounded || obstacles == null || hit && spans == null) { return hit; }
        // A path near the lower edge of a walking band must still clear the beam
        // at the collider's resting height. These intervals already include its width.
        foreach (var interval in Headroom(shape))
        {
            if (interval.Max.X < Math.Min(a.X,b.X) || interval.Min.X > Math.Max(a.X,b.X) ||
                interval.Max.Y < Math.Min(a.Y,b.Y) || interval.Min.Y > Math.Max(a.Y,b.Y) ||
                interval.Breakable?.Removed == true || Passable(interval.Selective,shape) ||
                !ExteriorObstacles.SweptBoxIntersects(interval.Points,a,b,default,out var span)) { continue; }
            if (spans == null) { return true; }
            spans.Add(span);
            hit = true;
        }
        return hit;
    }

    private Dictionary<Point,Obstacle[]>? headroom;
    private Point lastSize;
    private Obstacle[] lastHeadroom = [];

    private Obstacle[] Headroom(AgentShape shape)
    {
        var size = new Point(Restricted && CanCompress(shape) ? -shape.Right : shape.Right,shape.Top);
        if (size != lastSize)
        {
            if (lastSize != default) { (headroom ??= new())[lastSize] = lastHeadroom; }
            lastHeadroom = headroom?.GetValueOrDefault(size) ?? OverheadIntervals(shape);
            lastSize = size;
        }
        return lastHeadroom;
    }

    // A convex box containing the whole face is a conservative certificate for
    // any segment within it. A portal or platform action may extend outside.
    internal readonly record struct ClearBox(Vector2 Min, Vector2 Max)
    {
        internal bool Contains(Vector2 p) => p.X >= Min.X && p.X <= Max.X && p.Y >= Min.Y && p.Y <= Max.Y;
        internal bool Covers(Vector2 a, Vector2 b) => Max.X > Min.X && Contains(a) && Contains(b);
    }

    internal ClearBox ClearArea(Face face, AgentShape shape)
    {
        // A swim face always uses the full swimming footprint, even when
        // the live waterline has moved since the mesh was baked.
        if (Restricted || Key.Hull == null || face.Mode != NavAction.Swim &&
            (face.Mode != NavAction.Walk || Key.Hull.WaterVolume > 0)) { return default; }
        var v = face.Vertices;
        Vector2 lo = Vector2.Min(v[0],Vector2.Min(v[1],v[2])), hi = Vector2.Max(v[0],Vector2.Max(v[1],v[2]));
        if (obstacles != null)
        {
            shape = Footprint(shape,default,default,face.Mode,out bool grounded);
            Vector2 min = lo + shape.Low, max = hi + shape.High;
            // Include even currently disabled selective colliders. Their state can change.
            foreach (var obstacle in obstacles)
            {
                if (obstacle.Max.X >= min.X && obstacle.Min.X <= max.X &&
                    obstacle.Max.Y >= min.Y && obstacle.Min.Y <= max.Y) { return default; }
            }
            if (grounded)
            {
                foreach (var interval in Headroom(shape))
                {
                    if (interval.Max.X >= lo.X && interval.Min.X <= hi.X &&
                        interval.Max.Y >= lo.Y && interval.Min.Y <= hi.Y) { return default; }
                }
            }
        }
        return new(lo + Offset,hi + Offset);
    }

    private Obstacle[] OverheadIntervals(AgentShape shape)
    {
        List<Obstacle>? blocked = null;
        Paths64? decks = null;
        // Test the upper half along the support. A diagonal beam can begin
        // below the low end of a flight and still obstruct it further up.
        var upper = shape with { Bottom = 0 };
        const float scale = 64;
        foreach (var (support,stair,_,maxY) in roomGeometry!.Supports)
        {
            var line = support.Offset(Vector2.UnitY * WalkOffset);
            if (line.B.X <= line.A.X || line.A.Y > maxY) { continue; }
            var a = line.A + bakeOffset;
            var b = line.B + bakeOffset;
            var down = Vector2.UnitY * ((stair == null ? WalkBandHalfHeight : StairHalfHeight) + 0.5f);
            foreach (var obstacle in obstacles!)
            {
                if (obstacle.Min.X >= b.X + shape.Right || obstacle.Max.X <= a.X + shape.Left ||
                    obstacle.Min.Y >= Math.Max(a.Y,b.Y) + shape.Top ||
                    obstacle.Max.Y <= Math.Min(a.Y,b.Y) ||
                    !ExteriorObstacles.SweptBoxIntersects(obstacle.Points,a,b,upper,out var span,0.01f)) { continue; }
                var left = Vector2.Lerp(a,b,span.Start);
                var right = Vector2.Lerp(a,b,span.End);
                if (right.X <= left.X) { continue; }
                if (Restricted && stair == null && CanCompress(shape) && CompressedSpan(left,right)) { continue; }
                if (stair != null)
                {
                    // The lower edge of a ramp can coincide with a usable deck.
                    // Only the extra resting-height guard belongs to the ramp.
                    // The actual swept collider and the deck's own guard still apply.
                    decks ??= DeckBands();
                    if (decks.Count != 0)
                    {
                        Paths64 guard = [[Scaled(left-down),Scaled(right-down),Scaled(right),Scaled(left)]];
                        var remainder = Clipper.Difference(guard,decks,FillRule.NonZero);
                        if (remainder.Count == 0) { continue; }
                        Clipper.Triangulate(remainder,out var triangles);
                        foreach (var t in triangles)
                        {
                            Vector2 p = MeshMath.Vec(t[0])/scale, q = MeshMath.Vec(t[1])/scale, r = MeshMath.Vec(t[2])/scale;
                            (blocked ??= []).Add(new([p,q,r],Vector2.Min(p,Vector2.Min(q,r)),
                                Vector2.Max(p,Vector2.Max(q,r)),obstacle.Selective,Breakable:obstacle.Breakable));
                        }
                        if (triangles.Count != 0) { continue; }
                    }
                }
                (blocked ??= []).Add(new([left-down,right-down,right,left],
                    Vector2.Min(left,right)-down,Vector2.Max(left,right),obstacle.Selective,Breakable:obstacle.Breakable));
            }
        }
        return blocked?.ToArray() ?? [];

        static Point64 Scaled(Vector2 point) => MeshMath.Pt(point * scale);

        Paths64 DeckBands()
        {
            var bands = new Paths64();
            var up = Vector2.UnitY * WalkBandHalfHeight;
            foreach (var (support,stair,_,maxY) in roomGeometry.Supports)
            {
                if (stair != null || support.A.Y + WalkOffset > maxY || support.B.X <= support.A.X) { continue; }
                var (a,b) = support.Offset(bakeOffset + Vector2.UnitY * WalkOffset);
                bands.Add([Scaled(a-up),Scaled(b-up),Scaled(b+up),Scaled(a+up)]);
            }
            return bands;
        }
    }

    private static bool Passable(SelectiveColliderComponent? gate,AgentShape shape) => gate != null &&
        (gate.Item.Removed || !gate.ColliderEnabled || gate.SpeciesAllowedToPass.Contains(shape.Species) ||
        shape.Carried && gate.AllowPassingIfSelectedByAnotherCharacter);

    internal bool HitsObstacle(Vector2 a, Vector2 b, AgentShape shape, List<(float Start,float End)>? spans, bool capsule = false)
    {
        if (obstacles == null) { return false; }
        var min = Vector2.Min(a,b) + shape.Low;
        var max = Vector2.Max(a,b) + shape.High;
        bool hit = false;
        foreach (var obstacle in obstacles)
        {
            if (obstacle.Max.X <= min.X || obstacle.Min.X >= max.X ||
                obstacle.Max.Y <= min.Y || obstacle.Min.Y >= max.Y) { continue; }
            if (obstacle.Breakable?.Removed == true || Passable(obstacle.Selective,shape)) { continue; }
            if (capsule
                ? !ExteriorObstacles.SweepCapsule(obstacle.Points,a,b,new(shape.Left,shape.Bottom,shape.Right,shape.Top),out var interval)
                : !ExteriorObstacles.SweptBoxIntersects(obstacle.Points,a,b,shape,out interval,0.01f)) { continue; }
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
        AddFreeSpans(edge,spans,result,margin:0.02f);
    }

    // Portal endpoints need a small gap from blockers. Physical floors keep their full span.
    private static void AddFreeSpans(Portal edge, List<(float Start,float End)> spans, List<Portal> result, float margin = 0)
    {
        if (spans.Count == 0) { result.Add(edge); return; }
        spans.Sort();
        float start = 0;
        float inset = margin == 0 ? 0 : margin / Math.Max(margin,Vector2.Distance(edge.A,edge.B));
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
        Func<Face,Vector2,bool> allowed, Func<Vector2,float>? preference = null,
        Func<Face,Vector2,float>? placementPenalty = null, QueryPolicy? crewDestination = null)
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
            var mode = crewDestination == null ? face.Mode : DestinationMode(face,point,shape,crewDestination);
            if (crewDestination == null && !shape.Walk && Key.Hull != null && !QueryPolicy.BelowWater(this,point)) { mode = null; }
            if (mode == null)
            {
                if (!TryWaterLanding(face,world,point,shape,out point)) { continue; }
                distance = Vector2.DistanceSquared(point,world);
                if (distance > range * range || distance > score) { continue; }
                mode = NavAction.Swim;
            }
            if (!Blocked(point,point,shape,mode))
            {
                Consider(face,point,distance);
                if (score < 0.001f) { break; }
                continue;
            }
            parts ??= [];
            for (int i = 0; i < 3; i++)
            {
                var vertex = ToWorld(face.Vertices[i]);
                ClearParts(new(point,vertex),shape,mode.Value,parts);
                foreach (var part in parts) { Consider(face,part.A); }
                ClearParts(new(vertex,ToWorld(face.Vertices[(i+1)%3])),shape,mode.Value,parts);
                foreach (var part in parts) { Consider(face,MeshMath.Closest(part.A,part.B,world)); }
            }
        }
        return (best,result);

        void Consider(Face face, Vector2 candidate, float distanceSquared = -1)
        {
            if (crewDestination == null && !shape.Walk && Key.Hull != null && !QueryPolicy.BelowWater(this,candidate)) { return; }
            if (distanceSquared < 0)
            {
                distanceSquared = Vector2.DistanceSquared(candidate,world);
                if (distanceSquared > range * range) { return; }
                // Clipping away a blocker can move the point across the waterline.
                if (crewDestination != null && (DestinationMode(face,candidate,shape,crewDestination) is not { } mode ||
                    Blocked(candidate,candidate,shape,mode))) { return; }
            }
            float cost = distanceSquared + (preference?.Invoke(candidate) ?? 0);
            if (cost > score || !allowed(face,candidate)) { return; }
            // Expensive nonnegative penalties (e.g. tool line of sight)
            // only apply to viable projections that could still win.
            if (placementPenalty != null)
            {
                cost += placementPenalty(face, candidate);
                if (cost > score) { return; }
            }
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
