using Clipper2Lib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class Region
{
    internal sealed record Ramp(Portal Surface, Vector2[] Extension);
    private List<Ramp>? restricted;
    internal Ramp[]? RampSnapshot() => restricted?.ToArray();
    internal bool Restricted => restricted != null;

    private static bool HasIncline(Vector2[] polygon)
    {
        for (int i = 0; i < polygon.Length; i++)
        {
            var edge = polygon[(i+1)%polygon.Length]-polygon[i];
            if (Math.Abs(edge.X) > 1 && Math.Abs(edge.Y) > 1) { return true; }
        }
        return false;
    }

    // Ragdoll height is a spring target. On an incline the controller can
    // continue walking while the ceiling holds the capsule below that target.
    // Only extend under an actual overhang, never under a flat low beam.
    private void AddRestrictedRamp(Portal floor, RoomGeometry room, List<Portal> runs,
        List<(float Start,float End)> cuts, Paths64 allowed, Dictionary<NavTag,Paths64> layers, int index)
    {
        if (obstacles == null || floor.B.X < room.Bounds.Left || floor.A.X > room.Bounds.Right ||
            Math.Min(floor.A.Y,floor.B.Y) >= room.Bounds.Y ||
            Math.Max(floor.A.Y,floor.B.Y)+WalkOffset < room.Bounds.Y-room.Bounds.Height) { return; }
        var crew = NavigationWorld.Instance.CrewShape;
        var half = WalkOffset == crew.StandingOffset ? crew.High : WalkOffset == crew.Crouch.HeightFromFloor
            ? new Vector2(crew.Crouch.HalfWidth,crew.Crouch.HalfHeight) : default;
        if (half.Y <= 0 || half.Y >= WalkOffset) { return; }
        // Reserve a fifth of the normal suspension travel. Grounded samples on
        // narrowing slopes retain about 1/4 of it even on the steepest contact.
        float minimum = MathF.Ceiling(half.Y + (WalkOffset-half.Y)*0.2f);
        var center = floor.Offset(bakeOffset + Vector2.UnitY * WalkOffset);
        var footprint = new NavBounds(0,minimum-WalkOffset,0,half.Y);
        foreach (var roof in obstacles)
        {
            if (roof.Selective != null || !roof.Wall || roof.Max.X <= center.A.X || roof.Min.X >= center.B.X ||
                floor.A.Y == floor.B.Y && !HasIncline(roof.Points) ||
                roof.Min.Y >= Math.Max(center.A.Y,center.B.Y)+half.Y ||
                roof.Max.Y <= Math.Min(center.A.Y,center.B.Y)+footprint.Bottom ||
                !ExteriorObstacles.SweepBounds(roof.Points,center.A,center.B,footprint,out var span)) { continue; }
            float lead = half.X / (floor.B.X-floor.A.X);
            var a = Vector2.Lerp(floor.A,floor.B,Math.Max(0,span.Start-lead));
            var b = Vector2.Lerp(floor.A,floor.B,Math.Min(1,span.End+lead));
            if (b.X <= a.X || b.X < room.Bounds.Left || a.X > room.Bounds.Right ||
                Math.Min(a.Y,b.Y)+minimum >= room.Bounds.Y ||
                Math.Max(a.Y,b.Y)+WalkOffset < room.Bounds.Y-room.Bounds.Height) { continue; }
            SupportedRuns(new(a,b),runs,cuts,minimum);
            foreach (var run in runs)
            {
                if (run.B.X - run.A.X < 1) { continue; }
                var low = run.Offset(Vector2.UnitY * minimum);
                var top = run.Offset(Vector2.UnitY * WalkOffset);
                Path64 band = [MeshMath.Pt(low.A),MeshMath.Pt(low.B),MeshMath.Pt(top.B),MeshMath.Pt(top.A)];
                allowed.Add(band);
                if (room.Conditions != null) { TrackFloor(band,room.Condition(index)); }
                const NavTag tag = NavTag.Walk | NavTag.Floor;
                if (!layers.TryGetValue(tag,out var mask)) { layers.Add(tag,mask = []); }
                mask.Add(band);
                var seam = top.Offset(bakeOffset - Vector2.UnitY * WalkBandHalfHeight);
                (restricted ??= []).Add(new(run.Offset(bakeOffset),
                    [low.A+bakeOffset,low.B+bakeOffset,seam.B,seam.A]));
            }
        }
    }

    private static bool CanCompress(AgentShape shape) => shape.Right > 0 && shape.Right <= shape.Top &&
        !shape.Carried && shape.Crouch.HeightFromFloor > 0 && shape.GroundedHalfSize == default;

    private bool CompressedSpan(Vector2 left, Vector2 right)
    {
        var down = Vector2.UnitY*WalkOffset;
        foreach (var ramp in restricted!)
        {
            var run = ramp.Surface;
            if (Vector2.DistanceSquared(MeshMath.Closest(run.A,run.B,left-down),left-down) < 0.01f &&
                Vector2.DistanceSquared(MeshMath.Closest(run.A,run.B,right-down),right-down) < 0.01f)
            { return true; }
        }
        return false;
    }

    internal bool NearRamp(Vector2 local)
    {
        if (restricted == null) { return false; }
        foreach (var ramp in restricted)
        {
            var run = ramp.Surface;
            if (local.X < run.A.X-1 || local.X > run.B.X+1) { continue; }
            float floor = MathHelper.Lerp(run.A.Y,run.B.Y,(local.X-run.A.X)/(run.B.X-run.A.X));
            if (local.Y > floor && local.Y < floor+WalkOffset+WalkBandHalfHeight) { return true; }
        }
        return false;
    }
}
