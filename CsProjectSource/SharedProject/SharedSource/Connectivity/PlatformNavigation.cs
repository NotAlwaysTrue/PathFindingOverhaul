using Barotrauma;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal readonly record struct PlatformDrop(Structure Surface, bool OntoPlatform, bool Forced)
{
    // Ragdoll only corrects standing height below ImpactTolerance. Leave
    // one physics step for contact, and don't cross the entire 16-unit
    // platform probe allowance in a single step.
    internal const float ProbeDepth = 16;
    internal static float ReleaseSpeed(HumanoidAnimController anim) => anim.ImpactTolerance / 3;

    internal static bool CanLand(HumanoidAnimController anim, float height, float downwardSpeed, bool ontoPlatform)
    {
        float gravity = Math.Max(0, -GameMain.World.Gravity.Y);
        const float dt = (float)Timing.Step;
        float limit = anim.ImpactTolerance;
        if (ontoPlatform) { limit = Math.Min(limit, ConvertUnits.ToSimUnits(ProbeDepth) / dt); }
        limit -= gravity * dt;
        return limit > 0 && downwardSpeed * downwardSpeed + 2 * gravity * ConvertUnits.ToSimUnits(height) < limit * limit;
    }
}

internal sealed partial class Region
{
    internal List<(Portal Span, Structure Platform)>? Platforms;
    internal bool DropsPrepared;
    internal readonly Dictionary<Face, List<(Face To, Vector2 Start, Vector2 End, Structure Platform)>> Drops = new();
}

internal sealed partial class NavigationWorld
{
    // Resolve destinations after triangulation. A platform at the bottom of
    // one Hull can open directly into the Hull below, in the same local frame.
    internal void PreparePlatformDrops(Region room)
    {
        if (room.Platforms == null || room.Key.Hull is not Hull hull) { return; }
        if (room.DropsPrepared)
        {
            if (frozen || preparing || !room.Drops.Values.Any(list => list.Any(d => d.To.Region.Obsolete))) { return; }
            room.Drops.Clear();
        }
        var rect = hull.Rect;
        var origin = room.ToLocal(hull.Submarine?.Position ?? Vector2.Zero);
        var hits = new List<(float Enter, float Exit, Face Face)>();
        foreach (var (span, platform) in room.Platforms)
        {
            float left = Math.Max(span.A.X, rect.Left + origin.X);
            float right = Math.Min(span.B.X, rect.Right + origin.X);
            if (left >= right) { continue; }
            // Leave options on either side of a central obstruction.
            int count = (int)Math.Ceiling((right - left) / 64);
            for (int i = 0; i < count; i++)
            {
                float x = left + (right - left) * ((i + 0.5f) / count);
                var start = Vector2.Lerp(span.A, span.B, (x - span.A.X) / (span.B.X - span.A.X));
                float bottom = rect.Y - rect.Height + origin.Y;
                if (start.Y <= bottom || start.Y > rect.Y + origin.Y) { continue; }
                var end = new Vector2(start.X, bottom);
                Collect(room, start, end);
                if (hits.Count == 0 || hits[0].Enter > 0 || hits[0].Face.Has(NavTag.Swim) ||
                    !hits[0].Face.Has(NavTag.Walk | NavTag.Platform)) { continue; }
                var from = hits[0].Face;
                // Merge the entire continuous walking strip at the departure.
                // Internal triangle edges in a staircase are not drop targets.
                int next = 1;
                float covered = hits[0].Exit;
                while (next < hits.Count && hits[next].Enter <= covered + 0.00001f)
                { covered = Math.Max(covered, hits[next++].Exit); }
                // Stacked platforms can form one continuous walkable slope.
                // Only its bottom platform leads into the unsupported span.
                if (covered * (start.Y - bottom) > Region.WalkBandHalfHeight + 1) { continue; }
                if (next == hits.Count)
                {
                    if (covered >= 1) { continue; }
                    var below = AdjacentRooms(hull).FirstOrDefault(h => h.Rect.Y == rect.Y - rect.Height &&
                        x > h.Rect.Left + origin.X && x < h.Rect.Right + origin.X);
                    if (below == null) { continue; }
                    end.Y -= below.Rect.Height;
                    Collect(Geometry(RegionKey.Room(below), MinimumCharacterShape with { StandingOffset = room.WalkOffset }), start, end);
                    if (hits.Count == 0) { continue; }
                    next = 0;
                }
                // Aim inside the landing strip. The swim mesh begins 8 units
                // above water. Leave room for the AI's arrival radius so it
                // doesn't finish the objective while still above the platform.
                var hit = hits[next];
                float inset = hit.Face.Mode == NavAction.Swim ? 8 + 32 : Region.WalkBandHalfHeight;
                float aim = hit.Enter + inset / (start.Y - end.Y);
                while (hit.Exit < aim && next + 1 < hits.Count && hits[next+1].Enter <= hit.Exit + 0.00001f &&
                    hits[next+1].Face.Mode == hit.Face.Mode)
                { hit = hits[++next]; }
                var landing = Vector2.Lerp(start, end, Math.Min(aim,hit.Exit));
                if (!room.Drops.TryGetValue(from, out var list)) { room.Drops[from] = list = []; }
                list.Add((hit.Face, start, landing, platform));
            }
        }
        room.DropsPrepared = true;

        void Collect(Region region, Vector2 start, Vector2 end)
        {
            hits.Clear();
            foreach (var face in region.RawFaces)
            {
                if (face.Mode is NavAction.Walk or NavAction.Swim &&
                    face.Clip(start,end,out float enter,out float exit) && exit > enter)
                { hits.Add((enter,exit,face)); }
            }
            hits.Sort(static (a,b) => a.Enter.CompareTo(b.Enter));
        }
    }

    // A one-way platform may have no incoming path from a spawn. Only its
    // actual occupant can use it as a departure, and only into the known mesh.
    internal bool CanLeavePlatform(Face face, AgentShape shape, Vector2 start)
    {
        var room = face.Region;
        if (!face.Has(NavTag.Walk | NavTag.Platform) || face.Has(NavTag.Swim) ||
            shape.Actor is not { } actor || !shape.Walk || room.Obsolete ||
            actor.CurrentHull != room.Key.Hull || Vector2.DistanceSquared(actor.WorldPosition,start) > 1)
        { return false; }
        var local = room.ToLocal(start);
        if (!face.Island.Faces.Exists(f => f.Has(NavTag.Platform) &&
            Vector2.DistanceSquared(f.Closest(local),local) < 1)) { return false; }
        PreparePlatformDrops(room);
        foreach (var source in room.Drops.Keys)
        {
            if (source.Island != face.Island) { continue; }
            foreach (var exit in PlatformExits(source,shape))
            {
                if (exit.To.Island != face.Island && Reachable(exit.To,shape)) { return true; }
            }
        }
        return false;
    }

    internal IEnumerable<Crossing> PlatformExits(Face face, AgentShape shape)
    {
        var room = face.Region;
        if (!shape.Character || !shape.Walk) { yield break; }
        PreparePlatformDrops(room);
        if (!room.Drops.TryGetValue(face, out var drops)) { yield break; }
        foreach (var drop in drops)
        {
            if (TryPlatformExit(room,shape,drop,out var exit)) { yield return exit; }
        }
    }

    // The frozen indoor search already has the list of candidate drops.
    // Recheck each against live geometry without allocating an iterator.
    internal static bool TryPlatformExit(Region room, in AgentShape shape,
        (Face To, Vector2 Start, Vector2 End, Structure Platform) drop, out Crossing exit)
    {
        exit = default;
        var (to, start, end, platform) = drop;
        if (!shape.Character || !shape.Walk) { return false; }
        if (platform.Removed || platform.IsDisabled || to.Region.Obsolete || !to.Allows(shape)) { return false; }
        var at = room.ToWorld(start);
        var landing = to.Region.ToWorld(end);
        // Keep physically open drops visible to reachability. The route
        // search defers risky ones until all ordinary postures fail.
        bool forced = false;
        bool platformLanding = to.Has(NavTag.Platform) && !to.Has(NavTag.Floor);
        if (shape.Actor?.AnimController is HumanoidAnimController anim)
        {
            float height = start.Y - end.Y;
            bool tooHigh = ConvertUnits.ToSimUnits(height) > anim.ImpactTolerance / 2;
            if (to.Mode == NavAction.Swim && tooHigh) { return false; }
            // A one-way landing must arrest the fall before the next
            // drop. Reserve the allowed release speed for that landing.
            forced = to.Mode != NavAction.Swim && (tooHigh || !PlatformDrop.CanLand(anim, height,
                platformLanding ? PlatformDrop.ReleaseSpeed(anim) : 0, platformLanding));
        }
        if (QueryPolicy.BelowWater(room, at) || room.Blocked(at, landing, shape, to.Mode)) { return false; }
        if (room != to.Region)
        {
            if (to.Region.Blocked(at, landing, shape, to.Mode)) { return false; }
            // Hatches require their own interaction. Never bypass a closed
            // or undersized passage by falling across the Hull boundary.
            var seam = new Vector2(at.X, room.Key.Hull!.WorldRect.Y - room.Key.Hull.Rect.Height);
            foreach (var gap in room.Key.Hull.ConnectedGaps)
            {
                if (gap.linkedTo.Contains(to.Region.Key.Hull!) && CoversSeam(gap,new(seam,seam),shape) &&
                    (gap.ConnectedDoor != null || !Usable(gap,0,shape) || !FitsOpening(gap,seam,shape))) { return false; }
            }
        }
        exit = new(to, new(at,at), landing, Action:true, Drop:new(platform,platformLanding,forced));
        return true;
    }

    private IEnumerable<Face> IncomingPlatforms(Region room, FaceIsland target, AgentShape shape)
    {
        var hull = room.Key.Hull!;
        var above = AdjacentRooms(hull).Where(h => h.Rect.Y - h.Rect.Height == hull.Rect.Y);
        foreach (var source in above.Select(h => Geometry(RegionKey.Room(h),shape)).Prepend(room))
        {
            PreparePlatformDrops(source);
            foreach (var face in source.Drops.Keys)
            {
                if (face.Island != target && PlatformExits(face,shape).Any(c => c.To.Island == target))
                { yield return face; }
            }
        }
    }
}
