using Barotrauma;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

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

    // The baked walking band survives the loss of an inclined floor. At its
    // high end a remaining section and the next deck can form a wedge.
    internal bool CrossesBrokenLip(SteeringPath path, AgentShape shape)
    {
        if (breachedWalls.Count == 0 || !shape.Walk || shape.StandingOffset <= 0 ||
            shape.Actor is not { AIController: HumanAIController, AnimController.InWater: false,
                Submarine: Submarine sub } actor) { return false; }

        foreach (var wall in breachedWalls)
        {
            if (wall.Removed || wall.Submarine != sub || wall.SectionCount < 2 || !wall.IsHorizontal) { continue; }
            var first = wall.SectionPosition(0, world: true);
            var last = wall.SectionPosition(wall.SectionCount - 1, world: true);
            int high = first.Y > last.Y ? 0 : wall.SectionCount - 1;
            int lower = high == 0 ? 1 : high - 1;
            if (!wall.SectionBodyDisabled(high) || wall.SectionBodyDisabled(lower) ||
                wall.Sections[high].gap is not { Removed: false, IsRoomToRoom: true } gap) { continue; }
            var tip = high == 0 ? first : last;
            var rise = tip - wall.SectionPosition(lower, world: true);
            if (rise.Y <= 0 || rise.Y < shape.High.X || Math.Abs(rise.X) < rise.Y) { continue; }

            var from = actor.WorldPosition;
            for (int i = path.CurrentIndex; i < path.Nodes.Count; i++)
            {
                var node = path.Nodes[i];
                var to = node.WorldPosition;
                if (node.CurrentHull is Hull room && room.Submarine == sub && gap.linkedTo.Contains(room) &&
                    node.Ladders == null && node.Stairs == null && !node.IsInWater &&
                    (tip.X - from.X) * rise.X > 0 && (to.X - tip.X) * rise.X >= 0)
                {
                    float y = MathHelper.Lerp(from.Y, to.Y, (tip.X - from.X) / (to.X - from.X));
                    if (Math.Abs(y - shape.WalkOffset - tip.Y) < shape.High.Y &&
                        !ExteriorObstacles.BreachClear(sub, tip, tip - Vector2.UnitY * shape.High.Y, shape))
                    { return true; }
                }
                from = to;
            }
        }
        return false;
    }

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
        InvalidateOutsideGaps();
    }

    private BreachIndex? GetBreachIndex(AgentShape shape)
    {
        if (!frozen || breachedWalls.Count == 0 || !shape.Character) { return null; }
        var profile = Profile(shape);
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
                    var entry = Project(room,center - outward,-outward);
                    var landing = Project(far,center + outward,outward);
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

        (Face? Face, Vector2 Point) Project(Region region,Vector2 point,Vector2 direction)
        {
            // First extend along the opening normal. Nearest-triangle projection
            // can shift the center above or below a narrow, otherwise clear breach.
            float range = Math.Max(96,profile.High.Y-profile.Low.Y);
            var end = point + Vector2.Normalize(direction)*range;
            var a = region.ToLocal(point);
            var b = region.ToLocal(end);
            var parts = new List<Portal>();
            Face? best = null;
            var result = end;
            foreach (var face in region.RawFaces)
            {
                if (!face.Allows(profile) || !face.Clip(a,b,out float lo,out float hi)) { continue; }
                var edge = new Portal(Vector2.Lerp(point,end,lo),Vector2.Lerp(point,end,hi));
                region.ClearParts(edge,profile,face.Mode,parts);
                if (parts.Count == 0) { continue; }
                var candidate = parts[0].A;
                if (Vector2.DistanceSquared(point,candidate) >= Vector2.DistanceSquared(point,result)) { continue; }
                result = candidate;
                best = face;
            }
            return best != null ? (best,result) : region.ProjectFor(profile,point,range,(_,_) => true);
        }
    }

    private IReadOnlySet<FaceIsland>? ReconnectedVesselRooms(AgentShape shape) => GetBreachIndex(shape)?.ReconnectedRooms;

    private void ExtendDockReachability(AgentShape profile, BreachIndex index)
    {
        var original = Reachability(profile).Known;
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
                var center = from.Region.ToWorld(from.Center);
                foreach (var exit in StaticExits(from,profile,center,center)) { Connect(from,exit); }
                foreach (var exit in PlatformExits(from,profile)) { Connect(from,exit); }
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

    private static IEnumerable<Crossing> BreachCrossings(Face face, AgentShape shape, float width, List<Crossing> exits)
    {
        foreach (var exit in exits)
        {
            if (exit.Gap is not Gap gap || !Usable(gap,width,shape)) { continue; }
            var entry = face.Region.ToWorld(exit.Via);
            var landing = exit.To.Region.ToWorld(exit.Landing);
            // The cached sweep tests the projected center. When walking
            // between decks the higher floor can force the head into a
            // remaining section. Check live water levels on both sides.
            if (gap is { IsHorizontal:true, IsRoomToRoom:true, Submarine: { } sub } &&
                shape.Walk && shape.WalkOffset > 0)
            {
                var height = Math.Max(face.Region.BreachCenterY(entry,shape),exit.To.Region.BreachCenterY(landing,shape));
                if (height > Math.Max(entry.Y,landing.Y) + 1 &&
                    !ExteriorObstacles.BreachClear(sub,new(entry.X,height),new(landing.X,height),shape)) { continue; }
            }
            // The two meshes move with the submarine, but nearby terrain and other vessels may move relative to it.
            RegionKey exterior = face.Region.Key.Hull == null ? face.Region.Key : exit.To.Region.Key;
            if (exterior.Hull == null && ExteriorObstacles.SegmentBlocked(exterior,entry,landing,shape,gap.Submarine)) { continue; }
            yield return exit with { Edge = new(entry,entry), Landing = landing };
        }
    }

    // A visible hole need not have a landing for this collider. On a
    // frozen mesh only indexed breaches contribute new crossings.
    internal bool HasBreachLink(Hull room, Gap gap, AgentShape shape)
    {
        if (!frozen || gap.ConnectedWall == null) { return true; }
        if (GetBreachIndex(shape)?.Regions.GetValueOrDefault(RegionKey.Room(room)) is not { } exits)
        { return false; }
        foreach (var exit in exits) { if (exit.Gap == gap) { return true; } }
        return false;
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
    static void Postfix(Structure __instance)
    {
        if (NavigationSettings.Core) { NavigationWorld.Instance.WallSectionsChanged(__instance); }
    }
}
