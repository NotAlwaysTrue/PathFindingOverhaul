using Barotrauma;
using Barotrauma.Items.Components;
using Clipper2Lib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class Region
{
    internal const float WalkBandHalfHeight = 12;
    private const int LadderHalfWidth = 10;
    private const int StairHalfHeight = 14;
    private const float MaxHorizontalSeamGap = 48f;
    // Five editor cells. Standing humans can clear this without running.
    internal const float MaxFloorStep = 80;
    private const float MaxWalkSlopeDegrees = 55f;
    private static readonly float MinWalkNormalY = MathF.Cos(MathHelper.ToRadians(MaxWalkSlopeDegrees));

    internal Ladder? LadderAt(Vector2 local)
    {
        var p = local - bakeOffset;
        foreach (var ladder in Ladders)
        {
            var item = ladder.Item;
            if (item.Removed || item.IsHidden || item.NonInteractable) { continue; }
            var r = item.Rect;
            if (Key.Exterior is Submarine sub)
            {
                if (item.Submarine == sub && Math.Abs(p.X - item.Position.X) <= LadderHalfWidth &&
                    p.Y >= r.Y - r.Height && p.Y <= r.Y && OnExteriorFace(p,NavTag.Climb)) { return ladder; }
            }
            else if (Math.Abs(p.X - item.Position.X) <= Math.Max(12, r.Width / 2) &&
                p.Y >= r.Y - r.Height - 10 && p.Y <= r.Y + 30) { return ladder; }
        }
        return null;
    }

    internal bool OnFloorStep(Vector2 world)
    {
        if (roomGeometry?.FloorSteps is not { } steps) { return false; }
        var foot = ToLocal(world) - bakeOffset - Vector2.UnitY * WalkOffset;
        foreach (var (a,b) in steps)
        {
            if (foot.X < a.X-1 || foot.X > b.X+1) { continue; }
            float t = Math.Clamp((foot.X-a.X)/(b.X-a.X),0,1);
            if (Math.Abs(foot.Y-MathHelper.Lerp(a.Y,b.Y,t)) <= WalkBandHalfHeight+1) { return true; }
        }
        return false;
    }

    // A ladder can project a breach entry below the height at which the
    // controller can actually walk off it. Only count decks under the entry.
    internal float BreachCenterY(Vector2 entry, AgentShape shape)
    {
        if (roomGeometry == null || !shape.Walk || shape.WalkOffset <= 0 ||
            QueryPolicy.BelowWater(this,entry)) { return entry.Y; }
        var at = ToLocal(entry) - bakeOffset;
        float lift = 0;
        for (int i = 0; i < roomGeometry.PhysicalCount; i++)
        {
            var (line,_,platform,_) = roomGeometry.Supports[i];
            if (at.X < line.A.X || at.X > line.B.X || line.B.X <= line.A.X ||
                platform is { IsDisabled:true } or { Removed:true } ||
                roomGeometry.Condition(i)?.Carries(shape.Actor) == false) { continue; }
            float floor = MathHelper.Lerp(line.A.Y,line.B.Y,(at.X-line.A.X)/(line.B.X-line.A.X));
            if (floor <= at.Y) { lift = Math.Max(lift,floor + shape.WalkOffset - at.Y); }
        }
        return entry.Y + lift;
    }

    // Platform spans track the walking band. Recover the actual surface at the
    // collider in submarine coordinates. Climbers hang to one side of the ladder.
    internal float? LadderLanding(float colliderX, float exitY)
    {
        if (Platforms == null || Key.Hull == null) { return null; }
        float x = colliderX + bakeOffset.X;
        float best = WalkBandHalfHeight + 1;
        float? floor = null;
        foreach (var (span, platform) in Platforms)
        {
            if (platform.Removed || platform.IsDisabled || x < span.A.X || x > span.B.X) { continue; }
            float t = (x - span.A.X) / (span.B.X - span.A.X);
            float standingY = MathHelper.Lerp(span.A.Y,span.B.Y,t) - bakeOffset.Y;
            float distance = Math.Abs(standingY - exitY);
            if (distance > best) { continue; }
            best = distance;
            floor = standingY - WalkOffset;
        }
        return floor;
    }

    internal Structure? StairsAt(Vector2 local)
    {
        foreach (var (stair, segment) in StairRuns)
        {
            if (Key.Exterior is Submarine sub)
            {
                if (stair.Removed || stair.IsDisabled || stair.Submarine != sub ||
                    local.X < segment.A.X || local.X > segment.B.X) { continue; }
                float t = (local.X - segment.A.X) / (segment.B.X - segment.A.X);
                if (Math.Abs(local.Y - MathHelper.Lerp(segment.A.Y,segment.B.Y,t)) <= StairHalfHeight &&
                    OnExteriorFace(local,NavTag.Stairs)) { return stair; }
            }
            else if (Vector2.DistanceSquared(local, MeshMath.Closest(segment.A, segment.B, local)) < 24 * 24)
            { return stair; }
        }
        return null;
    }

    // A single ladder or stair can pass behind the hull and reappear on the other side.
    private bool OnExteriorFace(Vector2 local, NavTag tag)
    {
        foreach (var face in RawFaces)
        {
            if (face.Has(tag) && Vector2.DistanceSquared(local,face.Closest(local)) < 0.001f) { return true; }
        }
        return false;
    }

    internal static bool IsSteepAscent(RoutePoint from, RoutePoint to)
    {
        var delta = to.World - from.World;
        return delta.Y > Math.Abs(delta.X) && from.Gap == null && to.Gap == null &&
            from.Region == to.Region && from.Region.Key.Hull != null;
    }

    internal static bool IsDirectAscent(RoutePoint from, RoutePoint to, Character? actor = null) =>
        IsSteepAscent(from,to) && from.Region.CoversWalkingSegment(from.World, to.World,actor:actor);

    internal bool CoversWalkingSegment(Vector2 from, Vector2 to, bool useLadder = false, Character? actor = null)
    {
        var a = ToLocal(from);
        var b = ToLocal(to);
        bool Allows(Face face) => !face.Has(NavTag.Swim) &&
            (face.Has(NavTag.Walk) && face.Supported(actor) || useLadder && face.Has(NavTag.Climb));
        if (a == b) { return Project(from, 1, (face, _) => Allows(face)).Face != null; }
        var intervals = walkIntervals ??= new();
        intervals.Clear();
        foreach (var face in RawFaces)
        {
            if (Allows(face) && face.Clip(a, b, out float start, out float end))
            { intervals.Add((start, end)); }
        }
        // Path views round waypoint positions to integer coordinates.
        float endpointTolerance = Math.Min(1 / Vector2.Distance(a,b), 0.05f);
        return MeshMath.CoversSegment(intervals, endpointTolerance);
    }

    private static IEnumerable<Portal> StairTreads(Structure stair)
    {
        foreach (var (body,shape) in MeshMath.SolidPolygons(stair))
        {
            // Take the upward-facing edge of the physical tread, independent of the sprite.
            var polygon = MeshMath.Expand(MeshMath.WorldVertices(body,shape),Vector2.Zero,Vector2.Zero);
            Portal top = default;
            float longest = 0;
            for (int i = 0; i < polygon.Count; i++)
            {
                var a = MeshMath.Vec(polygon[i]); var b = MeshMath.Vec(polygon[(i+1)%polygon.Count]);
                float lengthSquared = Vector2.DistanceSquared(a,b);
                if (a.X <= b.X || lengthSquared <= longest) { continue; }
                top = new(b,a); longest = lengthSquared;
            }
            if (longest > 0) { yield return top; }
        }
    }

    private static bool Near(Rectangle a, Rectangle b, float margin)
        => a.Left <= b.Right + margin && a.Right >= b.Left - margin && a.Y >= b.Y - b.Height - margin && a.Y - a.Height <= b.Y + margin;

    private static bool WalkableEdge(Vector2[] vertices, int i, out Portal edge)
    {
        edge = default;
        // Test the physical slope before snapping the endpoints to the mesh grid.
        // The vertices include the pending item rotation even before its first update.
        var tangent = vertices[i] - vertices[(i+1)%vertices.Length];
        if (tangent.X < (MinWalkNormalY - 1e-6f) * tangent.Length()) { return false; }
        var a = MeshMath.Vec(MeshMath.Pt(vertices[i]));
        var b = MeshMath.Vec(MeshMath.Pt(vertices[(i + 1) % vertices.Length]));
        if (a.X <= b.X) { return false; }
        edge = new(b,a);
        return true;
    }

    private static Path64 WalkBand(Portal run, bool stairs)
    {
        var up = new Vector2(0,stairs ? StairHalfHeight : WalkBandHalfHeight);
        return [MeshMath.Pt(run.A-up),MeshMath.Pt(run.B-up),MeshMath.Pt(run.B+up),MeshMath.Pt(run.A+up)];
    }

    private static Paths64 ExposedEdges(Paths64 paths, (Path64 Path, Rect64 Bounds)[] obstacles)
    {
        var clip = new Clipper64();
        clip.AddOpenSubject(paths);
        var bounds = Clipper.GetBounds(paths);
        foreach (var (path,box) in obstacles)
        {
            if (box.left <= bounds.right && box.right >= bounds.left &&
                box.top <= bounds.bottom && box.bottom >= bounds.top) { clip.AddClip(path); }
        }
        var exposed = new Paths64();
        clip.Execute(ClipType.Difference,FillRule.NonZero,new Paths64(),exposed);
        return exposed;
    }

    private static Portal Slice(Portal line, float x1, float x2)
    {
        Vector2 At(float x) => Vector2.Lerp(line.A,line.B,(x-line.A.X)/(line.B.X-line.A.X));
        return new(At(x1),At(x2));
    }

    // Test the entire vertical segment from soles to center, not just its
    // endpoints. A thin deck may completely separate two otherwise free points.
    private void SupportedRuns(Portal line, List<Portal> result, List<(float Start,float End)> cuts, float height)
    {
        result.Clear();
        cuts.Clear();
        var a = line.A + bakeOffset;
        var b = line.B + bakeOffset;
        float low = Math.Min(a.Y,b.Y), high = Math.Max(a.Y,b.Y) + height;
        if (obstacles != null)
        foreach (var solid in obstacles)
        {
            if (solid.Selective != null || solid.Max.X <= a.X || solid.Min.X >= b.X ||
                solid.Max.Y <= low + 1 || solid.Min.Y >= high) { continue; }
            if (ExteriorObstacles.SweepBounds(solid.Points,a,b,new(0,1,0,height),out var span,0.01f))
            { cuts.Add(span); }
        }
        AddFreeSpans(line,cuts,result);
    }
}
