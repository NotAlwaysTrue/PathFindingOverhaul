using Barotrauma;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal sealed partial class NavigationWorld
{
    private sealed class BreachIndex
    {
        internal readonly Dictionary<Face,List<Crossing>> Faces = new();
        internal readonly Dictionary<RegionKey,List<Crossing>> Regions = new();
        internal readonly HashSet<FaceIsland> ReconnectedRooms = new();

        internal void Add(Face source, Vector2 from, Face target, Vector2 to, Gap gap)
        {
            var entry = source.Region.ToLocal(from);
            var edge = new Crossing(target,new(entry,entry),target.Region.ToLocal(to),gap,Action:true,ArrivalGap:gap);
            if (!Faces.TryGetValue(source,out var exits)) { Faces[source] = exits = []; }
            exits.Add(edge);
            if (!Regions.TryGetValue(source.Region.Key,out var exitsFromRegion))
            { Regions[source.Region.Key] = exitsFromRegion = []; }
            exitsFromRegion.Add(edge);
        }
    }

    private readonly HashSet<Structure> breachedWalls = new();
    private readonly Dictionary<AgentShape,BreachIndex> breachIndexes = new();
    internal long BreachRevision { get; private set; }

    private static bool HasBreach(Structure wall) => !wall.Removed && wall.Sections != null &&
        wall.Sections.Any(section => section.gap is { Removed: false, Open: > 0.05f } && section.damage >= wall.MaxHealth);

    internal void WallSectionsChanged(Structure wall)
    {
        if (!frozen || wall.Submarine == null) { return; }
        if (HasBreach(wall)) { breachedWalls.Add(wall); }
        else { breachedWalls.Remove(wall); }
        // A damaged or repaired adjacent wall can also change clearance at an existing opening.
        BreachRevision++;
        breachIndexes.Clear();
        outsideGaps.Clear();
    }

    private BreachIndex? GetBreachIndex(AgentShape shape)
    {
        if (!frozen || breachedWalls.Count == 0 || !shape.Character || BakedProfile(shape) is not AgentShape profile) { return null; }
        if (breachIndexes.TryGetValue(profile,out var index)) { return index; }
        index = new();
        foreach (var wall in breachedWalls)
        {
            if (wall.Removed || wall.Submarine is not Submarine sub || sub.Removed) { continue; }
            for (int i = 0; i < wall.Sections.Length; i++)
            {
                if (!wall.SectionBodyDisabled(i) || wall.Sections[i].gap is not Gap gap ||
                    !Usable(gap,0,profile) || gap.linkedTo.OfType<Hull>().FirstOrDefault(h => h.Submarine == sub) is not Hull inside)
                { continue; }
                var other = gap.linkedTo.OfType<Hull>().FirstOrDefault(h => h != inside);
                if (gap.IsRoomToRoom && other == null || other != null && other.Submarine != sub) { continue; }
                var room = Geometry(RegionKey.Room(inside),profile);
                var outward = OutsidePoint(gap,inside,profile) - gap.WorldPosition;
                if (outward == Vector2.Zero) { continue; }
                var far = other != null ? Geometry(RegionKey.Room(other),profile) :
                    Geometry(ExteriorObstacles.IsFixedScene(sub) ? RegionKey.Ocean(gap.WorldPosition + outward) : RegionKey.Shell(sub),profile);
                var tangent = gap.IsHorizontal ? Vector2.UnitY : Vector2.UnitX;
                float halfTravel = Math.Max(0,(gap.Size - profile.RequiredOpening(gap)) * 0.5f - 10);
                var middle = gap.WorldPosition;
                // Try the center and both sides of the opening. A floor or ceiling can
                // put the walkable band closer to one end of a tall breach.
                foreach (float offset in halfTravel > 1 ? new[] { 0f,-halfTravel,halfTravel } : [0f])
                {
                    var center = middle + tangent * offset;
                    var entry = Project(room,center - outward);
                    var landing = Project(far,center + outward);
                    if (entry.Face == null || landing.Face == null ||
                        Vector2.Dot(entry.Point-middle,outward) >= 0 || Vector2.Dot(landing.Point-middle,outward) <= 0 ||
                        !ExteriorObstacles.BreachClear(sub,entry.Point,landing.Point,profile)) { continue; }
                    index.Add(entry.Face,entry.Point,landing.Face,landing.Point,gap);
                    index.Add(landing.Face,landing.Point,entry.Face,entry.Point,gap);
                }
            }
        }
        ExtendDockReachability(profile,index);
        breachIndexes.Add(profile,index);
        return index;

        (Face? Face, Vector2 Point) Project(Region region,Vector2 point) =>
            region.Project(point,Math.Max(96,profile.Top - profile.Bottom),(f,_) => f.Allows(profile),raw:true);
    }

    internal IReadOnlySet<FaceIsland>? ReconnectedVesselRooms(AgentShape shape) => GetBreachIndex(shape)?.ReconnectedRooms;

    private void ExtendDockReachability(AgentShape profile, BreachIndex index)
    {
        var original = bakedReach[profile].Known;
        var frontier = new Queue<FaceIsland>();
        foreach (var (from,exits) in index.Faces)
        {
            if (!from.Region.RequiresDockingAccess || !original.GetValueOrDefault(from.Island)) { continue; }
            foreach (var exit in exits) { Connect(from,exit); }
        }
        while (frontier.TryDequeue(out var island))
        {
            foreach (var from in island.Faces)
            {
                if (from.ExitsFor(profile) is { } baked)
                {
                    foreach (var exit in baked) { Connect(from,exit); }
                }
                if (index.Faces.TryGetValue(from,out var exits))
                {
                    foreach (var exit in exits) { Connect(from,exit); }
                }
            }
        }

        void Connect(Face from, Crossing exit)
        {
            var to = exit.To;
            if (!to.Region.RequiresDockingAccess || from.Region.Key.Frame != to.Region.Key.Frame || !to.Allows(profile) ||
                original.GetValueOrDefault(to.Island) ||
                exit.Gap is Gap gap && !DockingOpening(gap,profile.Right - profile.Left,profile) ||
                !index.ReconnectedRooms.Add(to.Island)) { return; }
            frontier.Enqueue(to.Island);
        }
    }

    private IEnumerable<Crossing> BreachCrossings(Face face, AgentShape shape, float width)
    {
        if (GetBreachIndex(shape)?.Faces.GetValueOrDefault(face) is not { } exits) { yield break; }
        foreach (var exit in exits)
        {
            if (exit.Gap is not Gap gap || !Usable(gap,width,shape)) { continue; }
            var entry = face.Region.ToWorld(exit.Via);
            var landing = exit.To.Region.ToWorld(exit.Landing);
            // The two meshes move with the submarine, but nearby terrain and other vessels may move relative to it.
            RegionKey exterior = face.Region.Key.Hull == null ? face.Region.Key : exit.To.Region.Key;
            if (exterior.Hull == null && ExteriorObstacles.SegmentBlocked(exterior,entry,landing,shape,gap.Submarine)) { continue; }
            yield return exit with { Edge = new(entry,entry), Landing = landing };
        }
    }

    private IEnumerable<RegionKey> BreachNeighbors(RegionKey key, AgentShape shape, float width)
    {
        if (GetBreachIndex(shape)?.Regions.GetValueOrDefault(key) is not { } exits) { yield break; }
        foreach (var exit in exits)
        {
            if (exit.Gap is Gap gap && Usable(gap,width,shape)) { yield return exit.To.Region.Key; }
        }
    }
}

[HarmonyPatch(typeof(Structure), "UpdateSections")]
internal static class WallBreachChanged
{
    static void Postfix(Structure __instance) => NavigationWorld.Instance.WallSectionsChanged(__instance);
}
