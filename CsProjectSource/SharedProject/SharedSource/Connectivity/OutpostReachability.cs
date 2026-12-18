using Barotrauma;
using Barotrauma.Items.Components;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class NavigationWorld
{
    internal sealed class ReachMap(AgentShape profile)
    {
        internal readonly AgentShape Profile = profile;
        internal readonly Dictionary<FaceIsland, bool> Known = new();
#if CLIENT
        internal readonly List<(Face Face,Vector2 Local)> Seeds = new();
#endif
        internal Vector2 Origin;
#if DEBUG
        internal long Revision;
#endif
        internal long DoorRevision;
        internal bool Complete;
    }

    private readonly Dictionary<AgentShape, ReachMap> reachMaps = new();
    private readonly Dictionary<AgentShape,(double Checked,int Stamp,ReachMap Map)> vesselReach = new();
#if DEBUG
    private long nextReachRevision;
#endif
    private readonly Dictionary<AgentShape, Dictionary<RegionKey,List<(Gap Gap, Hull Hull)>>> outsideGaps = new();
    private readonly HashSet<SelectiveColliderComponent> observedSwitches = new();
#if CLIENT
    private ReachMap? previewMap, previewSource;
#endif
    private double lastPortCheck = -1;
    private int portPositions;
    private int portLayout;
    private readonly HashSet<AgentShape> positionDependentPorts = new();

    private void InvalidateOutsideGaps()
    {
        outsideGaps.Clear();
        positionDependentPorts.Clear();
    }
    private int topologyStamp;
    private double topologyChecked = -1;

    private void InvalidateReachability(bool exterior = true)
    {
        reachMaps.Clear();
        if (exterior) { vesselReach.Clear(); }
#if CLIENT
        previewMap = previewSource = null;
#endif
        InvalidateOutsideGaps();
    }

    private void ResetReachability()
    {
        topologyChecked = -1;
        lastPortCheck = -1;
        observedSwitches.Clear();
        doorAccess.Clear();
        InvalidateReachability();
    }

    private static void AddWaterState(ref HashCode stamp, Hull hull)
    {
        stamp.Add((int)Math.Floor((hull.Surface - hull.Rect.Y) / 12));
        stamp.Add(hull.WaterVolume > 0);
        stamp.Add(hull.WaterPercentage > 99);
    }

    private void AddWallState(ref HashCode stamp)
    {
        foreach (var wall in level!.ExtraWalls)
        {
            stamp.Add(wall); stamp.Add(wall.Body?.Position); stamp.Add(wall.Body?.Enabled);
            stamp.Add(wall is DestructibleLevelWall dw && dw.Destroyed);
        }
    }

    private void UpdateTopology()
    {
        if (topologyChecked == Timing.TotalTime) { return; }
        topologyChecked = Timing.TotalTime;
        var stamp = new HashCode();
        stamp.Add(level!.StartOutpost);
        stamp.Add(level.StartPosition);
        foreach (var sub in Submarine.Loaded) { stamp.Add(sub.ID); stamp.Add(sub.Position.ToPoint()); }
        foreach (var hull in Hull.HullList)
        {
            stamp.Add(hull.ID);
            AddWaterState(ref stamp,hull);
        }
        foreach (var gap in Gap.GapList)
        {
            stamp.Add(gap.ID); stamp.Add(Usable(gap, 0));
            stamp.Add(gap.ConnectedDoor?.CanBeTraversed);
            foreach (var link in gap.linkedTo) { stamp.Add(link.ID); }
        }
        foreach (var ladder in Ladder.List) { stamp.Add(ladder.Item.ID); stamp.Add(ladder.Item.IsHidden); }
        AddWallState(ref stamp);
        observedSwitches.RemoveWhere(s => s.Item.Removed);
        foreach (var s in observedSwitches) { stamp.Add(s.ColliderEnabled); }
        int current = stamp.ToHashCode();
        if (current == topologyStamp) { return; }
        topologyStamp = current;
        InvalidateReachability(exterior: false);
    }

    private ReachMap AddProfileOrigins(AgentShape profile, HashSet<FaceIsland> dockingIslands)
    {
        var map = BuildOriginsForProfile(profile,dockingIslands.Contains);
        foreach (var island in dockingIslands) { map.Known.TryAdd(island,true); }
        bakedReach.Add(profile,map);
        return map;
    }

    private ReachMap Reachability(AgentShape shape)
    {
        if (frozen)
        {
            var profile = Profile(shape);
            // CanClimb also drops when a human temporarily loses interaction
            // control. This does not disconnect decks from the docking port.
            // Actual endpoint and crossing checks still use the live shape.
            if (!shape.Climb && shape.Actor is { AIController: HumanAIController, Params.CanClimb: true })
            { profile = profile with { Climb = true }; }
            return bakedReach.TryGetValue(profile,out var exact) ? exact :
                AddProfileOrigins(profile,CollectDockingIslands(profile));
        }
        if (IsEditorTest) { return BuildOrigins(shape); }
        if (shape.Vessel is Submarine vessel)
        {
            bool cached = vesselReach.TryGetValue(shape, out var entry);
            if (cached && entry.Checked == Timing.TotalTime) { return entry.Map; }
            // The helm cannot enter rooms. Its own motion, bilge water and crew
            // opening doors do not change the exterior configuration space.
            var stamp = new HashCode();
            stamp.Add(level!.StartPosition);
            stamp.Add(level.StartOutpost?.WorldPosition.ToPoint());
            foreach (var other in Submarine.Loaded)
            {
                if (other == vessel || vessel.IsConnectedTo(other)) { continue; }
                stamp.Add(other.ID); stamp.Add(other.Position.ToPoint());
            }
            AddWallState(ref stamp);
            int value = stamp.ToHashCode();
            var exterior = cached && entry.Stamp == value ? entry.Map : BuildOrigins(shape);
            vesselReach[shape] = (Timing.TotalTime,value,exterior);
            return exterior;
        }
        UpdateTopology();
        long permissions = DoorRevision(shape.Actor);
        if (reachMaps.TryGetValue(shape, out var map) && map.DoorRevision == permissions) { return map; }
        map = BuildOrigins(shape);
        map.DoorRevision = permissions;
        return reachMaps[shape] = map;
    }

    internal ReachMap BuildOrigins(AgentShape shape) => BuildOriginsForProfile(shape,
        frozen ? Reachability(shape).Known.GetValueOrDefault : null);

    private ReachMap BuildOriginsForProfile(AgentShape shape, Func<FaceIsland,bool>? vesselReachable)
    {
        var map = new ReachMap(shape);
#if DEBUG
        map.Revision = ++nextReachRevision;
#endif
        var station = editorTestSub ?? level?.StartOutpost;
        var origin = level?.StartPosition ?? station!.WorldPosition;
        void Seed(Face face, Vector2 world, bool project)
        {
            map.Known[face.Island] = true;
#if CLIENT
            var local = face.Region.ToLocal(world);
            map.Seeds.Add((face, project ? face.Closest(local) : local));
#endif
        }
        void SeedRoom(Hull hull, Vector2 point)
        {
            var (face,at) = Geometry(RegionKey.Room(RoomAt(hull,point)), shape).Project(point, hull.Rect.Height, (candidate,_) => candidate.Allows(shape));
            if (face == null || face.Region.RequiresDockingAccess && vesselReachable?.Invoke(face.Island) == false) { return; }
            Seed(face,at,project:false);
        }
        if (station != null && shape.Character && shape.Walk)
        {
            foreach (var spawn in WayPoint.WayPointList)
            {
                if (spawn.Submarine == station && spawn.SpawnType.HasFlag(SpawnType.Human) && spawn.CurrentHull is Hull hull)
                { SeedRoom(hull, spawn.WorldPosition); }
            }
            if (map.Known.Count == 0 && Hull.HullList.Where(h => h.Submarine == station)
                .MinBy(h => Vector2.DistanceSquared(h.WorldPosition, station.WorldPosition)) is Hull startHull)
            { SeedRoom(startHull, startHull.WorldPosition); }
            map.Origin = station.WorldPosition;
            if (map.Known.Count != 0) { return map; }
        }
        // Without a station the origin belongs to the level's world-space mesh.
        // A vessel passing over that coordinate is a temporary obstacle.
        if (station != null)
        {
            // Swimmers and vessels depart from the station's exterior berth.
            var berth = WayPoint.WayPointList.Find(w => w.Submarine == station && w.SpawnType.HasFlag(SpawnType.Submarine));
            var b = station.Borders;
            origin = berth?.WorldPosition ?? station.WorldPosition + new Vector2(b.Center.X, b.Y - b.Height - shape.Top - 1);
        }
        map.Origin = origin;
        var key = RegionKey.Ocean(origin);
        if (Geometry(key, shape).Project(origin, 0.05f).Face is Face exact)
        {
            Seed(exact,origin,project:true);
            return map;
        }
        Face? nearest = null;
        float distance = float.PositiveInfinity;
        for (int x = key.X - 1; x <= key.X + 1; x++)
            for (int y = key.Y - 1; y <= key.Y + 1; y++)
            {
                var tile = new RegionKey(null, x, y);
                if (!InBounds(tile, origin, origin)) { continue; }
                var candidate = Geometry(tile, shape).Project(origin, distance);
                if (candidate.Face == null) { continue; }
                var d = Vector2.Distance(origin, candidate.Point);
                if (d >= distance) { continue; }
                nearest = candidate.Face; distance = d;
            }
        if (nearest != null) { Seed(nearest,origin,project:true); }
        return map;
    }

    // Walk incoming portals to prove that the origin can reach this island. This
    // lazy reverse search avoids meshing the entire level to reject a sealed room.
    private bool ReachedFromStart(FaceIsland island, ReachMap map)
    {
        if (map.Known.TryGetValue(island, out bool known)) { return known; }
        if (map.Complete) { return false; }
        foreach (var _ in TraceToStart(island, map.Profile, map)) { }
        return map.Known[island];
    }

    internal IEnumerable<bool> TraceToStart(FaceIsland island, AgentShape shape, ReachMap map)
    {
        if (map.Known.ContainsKey(island)) { yield break; }
        if (map.Complete) { yield break; }
        var parents = new Dictionary<FaceIsland, FaceIsland?> { [island] = null };
        var open = new PriorityQueue<FaceIsland, float>();
        open.Enqueue(island, 0);
        void Visit(Face from, FaceIsland child)
        {
            if (!parents.TryAdd(from.Island, child)) { return; }
            open.Enqueue(from.Island, Vector2.DistanceSquared(from.Center + from.Region.Offset, map.Origin));
        }
        while (open.TryDequeue(out var current, out _))
        {
            if (map.Known.TryGetValue(current, out bool known))
            {
                if (!known) { continue; }
                for (var path = parents[current]; path != null; path = parents[path]) { map.Known[path] = true; }
                yield break;
            }
            var region = current.Faces[0].Region;
            // The reverse flood follows incoming drops only.
            if (region.Key.Hull != null)
            {
                foreach (var source in IncomingPlatforms(region, current, shape)) { Visit(source, current); }
            }
            foreach (var f in current.Faces)
            {
                foreach (var n in f.Neighbors)
                { if (n.Face.Island != current && n.Face.Allows(shape)) { Visit(n.Face,current); } }
                foreach (var c in Crossings(f,shape,shape.Right - shape.Left,map.Origin,map.Origin,
                    upstream:true,ignoreDoorAccess:frozen))
                { if (c.To.Allows(shape)) { Visit(c.To, current); } }
                yield return true;
            }
        }
        foreach (var seen in parents.Keys) { map.Known[seen] = false; }
    }

#if CLIENT
    internal ReachMap? PreviewOrigin(AgentShape shape)
    {
        if (frozen && Level.Loaded != level) { return null; }
        if (Level.Loaded != level) { Clear(); level = Level.Loaded; }
        if (level == null && !IsEditorTest) { return null; }
        var source = Reachability(shape);
        if (frozen) { return source; }
        if (previewSource != source)
        {
            previewSource = source;
            previewMap = new ReachMap(source.Profile) { Origin = source.Origin, Complete = source.Complete };
            foreach (var entry in source.Known) { previewMap.Known.Add(entry.Key, entry.Value); }
        }
        return previewMap;
    }

    internal bool PreviewCurrent(ReachMap? map) => frozen || ReferenceEquals(map, previewMap);
#endif

    private List<(Gap Gap, Hull Hull)>? OutsideGaps(RegionKey tile, AgentShape shape)
    {
        if (frozen)
        {
            if (lastPortCheck != Timing.TotalTime)
            {
                lastPortCheck = Timing.TotalTime;
                var layout = new HashCode();
                var stamp = new HashCode();
                layout.Add(Gap.GapList.Count);
                foreach (var sub in Submarine.Loaded) { layout.Add(sub); stamp.Add(sub.Position); }
                int identity = layout.ToHashCode();
                int current = stamp.ToHashCode();
                if (identity != portLayout) { InvalidateOutsideGaps(); portLayout = identity; }
                else if (current != portPositions)
                {
                    foreach (var profile in positionDependentPorts) { outsideGaps.Remove(profile); }
                    positionDependentPorts.Clear();
                }
                portPositions = current;
            }
            shape = Profile(shape);
        }
        if (!outsideGaps.TryGetValue(shape, out var byTile))
        {
            outsideGaps[shape] = byTile = new();
            foreach (var gap in Gap.GapList)
            {
                if (gap.IsRoomToRoom || gap.linkedTo.OfType<Hull>().FirstOrDefault() is not Hull hull) { continue; }
                if (!frozen && !preparing && ExteriorObstacles.IsFixedScene(hull.Submarine)) { continue; }
                var key = OpenWaterKey(OutsidePoint(gap,hull,shape),shape,hull.Submarine);
                // A port projected onto its own shell stays in that local frame as
                // the boat translates. Ocean tiles for moving ports can change.
                if (frozen && (gap.Submarine != hull.Submarine || hull.Submarine == null ||
                    key.Exterior != hull.Submarine && !ExteriorObstacles.IsFixedScene(hull.Submarine)))
                { positionDependentPorts.Add(shape); }
                if (!byTile.TryGetValue(key, out var list)) { byTile[key] = list = []; }
                list.Add((gap, hull));
            }
        }
        return byTile.GetValueOrDefault(tile);
    }
}
