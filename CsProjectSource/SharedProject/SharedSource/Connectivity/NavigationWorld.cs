using Barotrauma;
using Barotrauma.Items.Components;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

[Flags]
internal enum VerticalDirection : byte
{
    None = 0, Ascend = 1, Drop = 2, OneWay = 4, Both = Ascend | Drop
}

internal readonly record struct Crossing(Face To, Portal Edge, Vector2 Landing, Gap? Gap = null, bool Action = false,
    Gap? ArrivalGap = null, Vector2? Entry = null, PlatformDrop? Drop = null, bool RequiresWater = false)
{
    internal Vector2 Via => Entry ?? Edge.Middle;
    internal bool IsPassageSpan => Action && Gap != null && Edge.A != Edge.B;
}

internal sealed class PassageAnchor(Face face,Vector2 point,Vector2 portal)
{
    internal readonly Face Face = face;
    internal readonly Vector2 Point = point, Portal = portal;
    internal Vector2 ExteriorPosition = new(float.NaN);
    internal AgentShape ExteriorShape;
    internal Face? ExteriorFace;
    internal Vector2 ExteriorLanding;
}

internal sealed partial class NavigationWorld
{
    internal static readonly NavigationWorld Instance = new();
    private readonly Dictionary<(RegionKey, AgentShape), Entry> regions = new();
    private readonly Queue<(RegionKey, AgentShape)> dirty = new();
    private readonly HashSet<(RegionKey, AgentShape)> pending = new();
    private Level? level;
    private readonly Dictionary<Submarine,Structure[]> stairs = new();
    private readonly Dictionary<Hull,Hull[]> adjacentRooms = new();
    internal Hull[] AdjacentRooms(Hull room)
    {
        if (!adjacentRooms.TryGetValue(room, out var found))
        {
            adjacentRooms[room] = found = Hull.HullList.Where(other => other != room && !other.Removed && !other.IsDisabled &&
                other.Submarine == room.Submarine && Adjacent(room.Rect, other.Rect)).ToArray();
        }
        return found;
    }
    internal Structure[] StairsFor(Submarine sub)
    {
        if (!stairs.TryGetValue(sub,out var found))
        { stairs[sub] = found = MapEntity.MapEntityList.OfType<Structure>().Where(s => s.Submarine == sub && s.StairDirection != Direction.None).ToArray(); }
        return found;
    }
    internal long Builds { get; private set; }
    internal double BuildMilliseconds { get; private set; }
    internal double PeakBuildMilliseconds { get; private set; }

    private sealed class Entry(Region mesh, int stamp)
    {
        internal Region Mesh = mesh;
        internal int Stamp = stamp;
        internal double Checked = Timing.TotalTime;
    }

    internal void Clear()
    {
        ClearActorReachability();
        foreach (var entry in regions.Values) { entry.Mesh.Obsolete = true; }
        QueryRevision++;
        regions.Clear();
        stairs.Clear();
        adjacentRooms.Clear();
        partitions.Clear();
        crewShape = null;
        editorTestSub = null;
        SeaBounds = null;
        bakedPassages.Clear();
        hiddenInteriorDoors.Clear();
        bakedReach.Clear();
        bakedHelms.Clear();
        shellIndexes.Clear();
        breachedWalls.Clear();
        breachIndexes.Clear();
#if CLIENT
        BreachRevision++;
#endif
        if (observedWorld != null) { observedWorld.BodyRemoved -= OnBodyRemoved; observedWorld = null; }
        movingSurfaces.Clear();
        mobileTerrain.Clear();
        fixedIce.Clear();
        ownedMeshes.Clear();
        swimAnchors.Clear();
        dockingAnchors.Clear();
        dockingRooms.Clear();
        dockingPassages.Clear();
        frozen = preparing = false;
        PreparationMilliseconds = 0;
        IndexMilliseconds = CompileWaitMilliseconds = 0;
        PreparedProfiles = 0;
        dirty.Clear();
        pending.Clear();
        ExteriorObstacles.Clear();
        Builds = 0;
        BuildMilliseconds = PeakBuildMilliseconds = 0;
        level = null;
        ResetReachability();
    }


    // Search room/tile connectivity first. An optimistic connection here only admits a
    // region to the detailed search; the triangle and action checks still decide passage.
    internal HashSet<RegionKey>? Corridor(RegionKey first, RegionKey last, AgentShape shape, float width, Vector2 a, Vector2 b,
        bool ignoreDoorAccess = false)
    {
        if (first == last) { return [first]; }
        var open = new PriorityQueue<RegionKey, float>();
        var distance = new Dictionary<RegionKey, float> { [first] = 0 };
        var parent = new Dictionary<RegionKey, RegionKey>();
        var closed = new HashSet<RegionKey>();
        open.Enqueue(first, 0);
        while (open.TryDequeue(out var k, out _))
        {
            if (!closed.Add(k)) { continue; }
            if (k == last)
            {
                var result = new HashSet<RegionKey> { k };
                while (parent.TryGetValue(k, out var prev)) { result.Add(prev); k = prev; }
                return result;
            }
            foreach (var next in CoarseEdges(k))
            {
                if (closed.Contains(next)) { continue; }
                float d = distance[k] + Vector2.Distance(k.WorldCenter, next.WorldCenter);
                if (distance.TryGetValue(next, out var old) && d >= old) { continue; }
                distance[next] = d; parent[next] = k;
                open.Enqueue(next, d + Vector2.Distance(next.WorldCenter, last.WorldCenter));
            }
        }
        return null;

        IEnumerable<RegionKey> CoarseEdges(RegionKey k)
        {
            if (frozen && breachedWalls.Count != 0)
            {
                foreach (var neighbor in BreachNeighbors(k,shape,width)) { yield return neighbor; }
            }
            if (k.Hull is Hull h)
            {
                foreach (var g in h.ConnectedGaps)
                {
                    if (!Usable(g, width, shape, ignoreDoorAccess)) { continue; }
                    if (g.linkedTo.OfType<Hull>().FirstOrDefault(o => o != h) is Hull other) { yield return RegionKey.Room(other); }
                    else if (!g.IsRoomToRoom) { yield return OpenWaterKey(OutsidePoint(g,h,shape),shape,h.Submarine); }
                }
                foreach (var other in AdjacentRooms(h)) { yield return RegionKey.Room(other); }
                if (frozen && dockingRooms.TryGetValue(h,out var ports))
                {
                    foreach (var port in ports)
                    { if (DockPeer(port,shape,width) is { } peer) { yield return RegionKey.Room(peer.Hull); } }
                }
                yield break;
            }
            var mesh = Geometry(k, shape);
            var index = GetShellIndex(shape);
            if (k.IsShell && index.Shells.TryGetValue(mesh,out var contacts))
            { foreach (var c in contacts) { if (c.SeaFace!=null) { yield return c.Tile; } } }
            else if (index.Tiles.TryGetValue(k,out var incoming))
            { foreach (var c in incoming) { yield return c.ShellFace.Region.Key; } }
            if (k.IsOcean) foreach (var (dx, dy) in Directions)
            {
                var next = new RegionKey(null, k.X + dx, k.Y + dy);
                if (InBounds(next, a, b) && mesh.Boundary.Any(e => TileSide(e.Edge, k, dx, dy))) { yield return next; }
            }
            if (!shape.Character) { yield break; }
            if (OutsideGaps(k, shape) is not { } gaps) { yield break; }
            foreach (var (g, inside) in gaps)
            {
                if (Usable(g, width, shape, ignoreDoorAccess)) { yield return RegionKey.Room(inside); }
            }
        }
    }

    internal Region Get(RegionKey key, AgentShape shape)
    {
        using var timing = new SimulationTime.Section();
        var mesh = Geometry(key, shape);
#if DEBUG
        if (level != null && !frozen)
        {
            var reach = Reachability(shape);
            if (mesh.ReachabilityVersion != reach.Revision)
            {
                foreach (var island in mesh.Islands)
                {
                    island.Reachable = ReachedFromStart(island, reach);
                }
                mesh.ReachabilityVersion = reach.Revision;
            }
        }
#endif
        return mesh;
    }

    internal bool Reachable(Face face, AgentShape shape)
    {
        if (face.Region.Obsolete || !face.Allows(shape)) { return false; }
        if (shape.Actor != null) { return ReachableFromActor(face,shape); }
        if (level == null && !IsEditorTest) { return true; }
        var origins = Reachability(shape);
        if (frozen && face.Region.RequiresDockingAccess && !origins.Known.GetValueOrDefault(face.Island) &&
            ReconnectedVesselRooms(shape)?.Contains(face.Island) == true) { return true; }
        return frozen && origins.Complete && face.Region.Key.IsShell ? ShellReachable(face.Island,shape,origins) :
            ReachedFromStart(face.Island,origins);
    }

    internal readonly struct DockAccess(ReachMap? origins, IReadOnlySet<FaceIsland>? reconnected)
    {
        // Projection checks access before Reachable. A lazy profile may only
        // know its seeds here, so prove missing islands on first use.
        internal bool Allows(Face face) => !face.Region.RequiresDockingAccess || origins == null ||
            reconnected?.Contains(face.Island) == true || Instance.ReachedFromStart(face.Island,origins);
    }

    // Docking/spawn exclusions apply to unowned queries. A live search
    // proves each crossing from its own source, including isolated rooms.
    internal DockAccess DockingAccess(AgentShape shape) => frozen && shape.Character && shape.Actor == null
        ? new(Reachability(shape), ReconnectedVesselRooms(shape)) : default;

    internal IEnumerable<Face> AvailableFaces(Region region,AgentShape shape)
    {
        foreach (var face in region.RawFaces)
        {
            var world = region.ToWorld(face.Center);
            if (Reachable(face,shape) && !region.Blocked(world,world,shape,face.Mode) &&
                !ExteriorObstacles.SegmentBlocked(region.Key,world,world,shape))
            { yield return face; }
        }
    }

    internal IEnumerable<(Face Face, Vector2 Point)> ClosestOceanPoints(Vector2 goal, Level level, AgentShape shape)
    {
        var bounds = SeaBounds ?? LevelSeaBounds(level);
        var origin = RegionKey.Ocean(goal);
        var tiles = new PriorityQueue<RegionKey, float>();
        var seen = new HashSet<RegionKey>();
        var points = new PriorityQueue<(Face Face, Vector2 Point), float>();
        EnqueueTile(Math.Clamp(origin.X, bounds.Left, bounds.Right), Math.Clamp(origin.Y, bounds.Bottom, bounds.Top));
        while (tiles.TryPeek(out _, out float tileDistance) || points.Count > 0)
        {
            // A tile's distance is a lower bound for all projections in it.
            if (points.TryPeek(out _, out float pointDistance) && (tiles.Count == 0 || pointDistance <= tileDistance))
            {
                var candidate = points.Dequeue();
                if (!candidate.Face.Region.Blocked(candidate.Point,candidate.Point,shape) &&
                    !ExteriorObstacles.SegmentBlocked(candidate.Face.Region.Key, candidate.Point, candidate.Point, shape))
                { yield return candidate; }
                continue;
            }

            var tile = tiles.Dequeue();
            var region = Geometry(tile, shape);
            var local = region.ToLocal(goal);
            foreach (var face in region.RawFaces)
            {
                if (!Reachable(face, shape)) { continue; }
                var point = region.ToWorld(face.Closest(local));
                points.Enqueue((face, point), Vector2.DistanceSquared(goal, point));
            }
            foreach (var (dx, dy) in Directions) { EnqueueTile(tile.X + dx, tile.Y + dy); }
        }

        void EnqueueTile(int x, int y)
        {
            if (!bounds.Contains(x, y)) { return; }
            var key = new RegionKey(null, x, y);
            if (!seen.Add(key)) { return; }
            var low = new Vector2(x, y) * RegionKey.TileSize;
            var high = low + new Vector2(RegionKey.TileSize);
            tiles.Enqueue(key, Vector2.DistanceSquared(goal, Vector2.Clamp(goal, low, high)));
        }
    }

    private void AddRegion((RegionKey Key, AgentShape Shape) id, Entry entry)
    {
        regions.Add(id, entry);
        object? owner = (object?)id.Key.Frame ?? id.Key.Surface;
        if (owner == null) { return; }
        if (!ownedMeshes.TryGetValue(owner,out var keys)) { ownedMeshes[owner] = keys = []; }
        keys.Add(id);
    }

    internal Region Geometry(RegionKey key, AgentShape shape)
    {
        shape = key.Hull == null ? MeshShape(shape) : RoomLayer(shape);
        // Only a room captured before the freeze can supply a new height layer.
        if (frozen)
        {
            if (Level.Loaded != level || key.Hull?.Removed == true) { return EmptyRegion; }
            if (regions.TryGetValue((key,shape),out var baked)) { return baked.Mesh.Obsolete ? EmptyRegion : baked.Mesh; }
            if (key.Hull == null || !regions.TryGetValue((key,RoomLayer(default)),out var basis) ||
                basis.Mesh.Obsolete) { return EmptyRegion; }
            var layer = new Region(key,shape,source:basis.Mesh);
            AddRegion((key,shape),new(layer,basis.Stamp));
            // Publish before resolving links. A platform or doorway can reference another layer.
            PreparePlatformDrops(layer);
            PrepareSwimAnchors(layer);
            return layer;
        }
        if (Level.Loaded != level) { Clear(); level = Level.Loaded; }
        if (ExteriorObstacles.IsFixedScene(key.Exterior)) { return EmptyRegion; }
        var id = (key, shape);
        regions.TryGetValue(id, out var entry);
        if (entry != null && (preparing || entry.Checked == Timing.TotalTime && !entry.Mesh.Obsolete)) { return entry.Mesh; }
        bool includeWater = true;
#if CLIENT
        includeWater = preparing || Screen.Selected is not SubEditorScreen;
#endif
        int stamp = preparing ? 0 : Signature(key, shape, includeWater);
        if (entry == null || entry.Stamp != stamp || entry.Mesh.Obsolete || entry.Mesh.SwitchesChanged)
        {
            long began = System.Diagnostics.Stopwatch.GetTimestamp();
            var mesh = new Region(key, shape, includeWater: includeWater,
                partition:key.Hull is Hull room ? Partition(room) : null);
            if (entry == null)
            {
                entry = new(mesh, stamp);
                AddRegion(id, entry);
            }
            else
            {
                entry.Mesh.Obsolete = true;
                entry.Mesh = mesh;
                entry.Stamp = stamp;
            }
            foreach (var s in mesh.Switches) { observedSwitches.Add(s.Component); }
            Builds++;
            double elapsed = System.Diagnostics.Stopwatch.GetElapsedTime(began).TotalMilliseconds;
            BuildMilliseconds += elapsed;
            PeakBuildMilliseconds = Math.Max(PeakBuildMilliseconds, elapsed);
        }
        entry.Checked = Timing.TotalTime;
        return entry.Mesh;
    }

    private static int Signature(RegionKey key, AgentShape shape, bool includeWater)
    {
        var hash = new HashCode();
        if (key.Hull is Hull h)
        {
            hash.Add(h.Rect);
            if (includeWater) { AddWaterState(ref hash,h); }
            foreach (var g in h.ConnectedGaps)
            {
                hash.Add(g.ID);
                hash.Add(g.Rect);
                hash.Add(key.RequiresDockingAccess && g.ConnectedDoor != null ? DockingOpening(g,0,shape) : Usable(g,0,shape));
            }
            foreach (var ladder in Ladder.List)
            {
                if (ladder.Item.Submarine == h.Submarine) { hash.Add(ladder.Item.ID); hash.Add(ladder.Item.IsHidden); }
            }
            return hash.ToHashCode();
        }
        if (key.Exterior != null) { return HashCode.Combine(key.Exterior.Borders); }
        if (key.Surface != null) { return key.Surface.GetHashCode(); }
        int s = RegionKey.TileSize;
        float x = key.X * s, y = key.Y * s;
        if (Level.Loaded?.ExtraWalls is { } walls)
        {
            float margin = (Region.TerrainSearchDepth(shape) + 1) * s / 2f;
            foreach (var w in walls)
            {
                if (w == Level.Loaded.SeaFloor || w.Body?.BodyType != FarseerPhysics.BodyType.Static) { continue; }
                foreach (var cell in w.Cells)
                {
                    if (!cell.IsPointInsideAABB(new(x + s / 2, y + s / 2), margin)) { continue; }
                    hash.Add(w);
                    hash.Add(w is DestructibleLevelWall dw && dw.Destroyed);
                    hash.Add(cell.Translation); hash.Add(cell.Body?.Enabled); break;
                }
            }
        }
        return hash.ToHashCode();
    }

    internal void Invalidate(MapEntity entity)
    {
        if (frozen) { return; }
        using var timing = new SimulationTime.Section();
        if (entity is Hull or Gap) { adjacentRooms.Clear(); partitions.Clear(); }
        if (entity is Structure && entity.Submarine != null) { stairs.Remove(entity.Submarine); }
        bool changesShell = entity is Hull or Structure || entity is Item item && item.GetComponent<Ladder>() != null;
        InvalidateReachability(exterior: changesShell);
        if (entity is Hull or Structure) { ExteriorObstacles.Dirty(entity.Submarine); }
        foreach (var (key, entry) in regions)
        {
            if (changesShell && entry.Mesh.Key.Exterior is Submarine sub && sub == entity.Submarine)
            {
                // Rebuild contacts with the new faces after an editor change.
                entry.Mesh.Obsolete = true;
                shellIndexes.Clear();
                continue;
            }
            if (entry.Mesh.Key.Hull is not Hull h || h.Submarine != entity.Submarine) { continue; }
            var r = h.Rect; var e = entity.Rect;
            if (entity is Hull or Gap || e.Right >= r.Left - 160 && e.Left <= r.Right + 160 && e.Y >= r.Y - r.Height - 160 && e.Y - e.Height <= r.Y + 160)
            {
                entry.Mesh.Obsolete = true;
                if (pending.Add(key)) { dirty.Enqueue(key); }
            }
        }
    }

    internal void RebuildPending()
    {
        if (frozen) { RefreshHiddenDoors(); return; }
        if (dirty.Count == 0 || !SimulationTime.HasTime) { return; }
        using var timing = new SimulationTime.Section();
        // Synchronous legacy calls can still demand a dirty tile before its scheduled turn.
        for (int i = 0; i < 2 && SimulationTime.HasTime && dirty.TryDequeue(out var key); i++)
        {
            pending.Remove(key);
            if (key.Item1.Hull?.Removed == true) { regions.Remove(key); continue; }
            if (regions.TryGetValue(key, out var entry) && entry.Mesh.Obsolete) { Geometry(key.Item1, key.Item2); }
        }
    }

    internal IEnumerable<Crossing> Crossings(Face face, AgentShape shape, float gapWidth, Vector2 start, Vector2 end,
        bool upstream = false, bool ignoreDoorAccess = false)
    {
        if (face.Region.Obsolete) { yield break; }
        if (face.Region.HeightVariant && !face.Region.PassagesPrepared) { GetPassageAnchors(face.Region); }
        if (!upstream && face.Region.Platforms != null)
        {
            foreach (var drop in PlatformExits(face, shape)) { yield return drop; }
        }
        // Docking links cross coordinate frames. Include them in the origin flood
        // before filtering either vessel, then evaluate the same ports at query time.
        if (shape.Character && face.Region.Key.Hull is Hull portRoom &&
            dockingRooms.TryGetValue(portRoom,out var ports))
        {
            foreach (var port in ports)
            {
                var from = dockingAnchors[port];
                if (DockPeer(port,shape,gapWidth) is not { } target) { continue; }
                var room = Geometry(RegionKey.Room(target.Hull),shape);
                foreach (var band in PassageOverlaps(face,from.Gap,room,target.Gap))
                {
                    foreach (var point in PassagePoints(face,band,shape)) { yield return point; }
                }
                // Ladder ends can stop short of the hatch plane.
                if (!GetPassageAnchors(face.Region).TryGetValue(from.Gap,out var anchor) || anchor.Face != face ||
                    !GetPassageAnchors(room).TryGetValue(target.Gap,out var peer)) { continue; }
                var at = face.Region.ToWorld(anchor.Portal);
                var landing = room.ToWorld(peer.Portal);
                if (FitsOpening(from.Gap,at,shape) && FitsOpening(target.Gap,landing,shape) &&
                    !face.Region.Blocked(at,face.Region.ToWorld(anchor.Point),shape,face.Mode) &&
                    !room.Blocked(landing,room.ToWorld(peer.Point),shape,peer.Face.Mode))
                { yield return new(peer.Face,new(at,at),landing,from.Gap,true,target.Gap); }
            }
        }
        if (!frozen && !preparing)
        {
            foreach (var c in ComputeCrossings(face,shape,gapWidth,start,end,upstream,ignoreDoorAccess)) { yield return c; }
            yield break;
        }
        if (shape.Character && breachedWalls.Count != 0 &&
            GetBreachIndex(shape)?.Faces.GetValueOrDefault(face) is { } breaches)
        {
            foreach (var crossing in BreachCrossings(face,shape,gapWidth,breaches)) { yield return crossing; }
        }
        foreach (var c in StaticExits(face,shape,start,end))
        {
            // TraceToStart visits ordinary neighbors before following incoming transitions.
            if (upstream && c.To.Region == face.Region && c.Gap == null && !c.Action) { continue; }
            if (!ResolveExit(face,c,shape,gapWidth,ignoreDoorAccess,out var exit)) { continue; }
            if (exit.IsPassageSpan)
            {
                foreach (var point in PassagePoints(face,exit,shape)) { yield return point; }
            }
            else { yield return exit; }
        }
        if (face.Region.Key.Hull==null)
        { foreach (var crossing in ShellCrossings(face,shape)) { yield return crossing; } }
        if (!shape.Character) { yield break; }
        if (face.Region.Key.Hull is Hull hull)
        {
            foreach (var gap in face.Region.Openings.Keys)
            {
                if (gap.IsRoomToRoom || !Usable(gap,gapWidth,shape,ignoreDoorAccess)) { continue; }
                foreach (var crossing in ExteriorPassages(face,gap,hull,shape)) { yield return crossing; }
            }
        }
        else if (OutsideGaps(face.Region.Key,shape) is { } openings)
        {
            foreach (var (gap,inside) in openings)
            {
                if (!Usable(gap,gapWidth,shape,ignoreDoorAccess)) { continue; }
                foreach (var crossing in ExteriorPassages(face,gap,inside,shape)) { yield return crossing; }
            }
        }
    }

    // Used by both the general crossing iterator and searches over frozen
    // interiors. Only the geometry is baked. Door access and width stay live.
    internal static bool ResolveExit(Face face, Crossing c, AgentShape shape, float gapWidth,
        bool ignoreDoorAccess, out Crossing exit)
    {
        exit = default;
        if (c.To.Region.Obsolete || c.Gap != null && !Usable(c.Gap,gapWidth,shape,ignoreDoorAccess)) { return false; }
        var edge = new Portal(face.Region.ToWorld(c.Edge.A),face.Region.ToWorld(c.Edge.B));
        var landing = c.To.Region.ToWorld(c.Landing);
        if (c.Gap is Gap gap)
        {
            if (edge.A != edge.B)
            {
                if (!c.Action)
                {
                    if (!ClipOpening(edge,gap,shape,out edge)) { return false; }
                    landing = edge.Middle;
                }
            }
            else if (!FitsOpening(gap,edge.Middle,shape) ||
                face.Region.Blocked(edge.Middle,landing,shape,face.Mode) ||
                c.To.Region.Blocked(edge.Middle,landing,shape,c.To.Mode)) { return false; }
        }
        exit = c with { Edge = edge, Landing = landing };
        return true;
    }

    private Crossing[] StaticExits(Face face, AgentShape shape, Vector2 start, Vector2 end)
    {
        if (face.StaticExits != null) { return face.StaticExits; }
        var region = face.Region;
        if (frozen && !region.HeightVariant) { return []; }
        if (region.HeightVariant) { shape = MinimumCharacterShape with { StandingOffset = region.WalkOffset }; }
        return face.StaticExits = ComputeCrossings(face,Profile(shape),shape.Right-shape.Left,start,end,false,structuralDoors:true)
            .Where(c => (c.To.Region.Key.Hull == null) == (region.Key.Hull == null) &&
                c.To.Region.Key.Frame == region.Key.Frame && c.To.Region.Key.Surface == region.Key.Surface)
            .Select(c => c with { Edge = new(region.ToLocal(c.Edge.A),region.ToLocal(c.Edge.B)), Landing = c.To.Region.ToLocal(c.Landing) }).ToArray();
    }

    private IEnumerable<Crossing> ComputeCrossings(Face face, AgentShape shape, float gapWidth, Vector2 start, Vector2 end,
        bool upstream, bool ignoreDoorAccess = false, bool structuralDoors = false)
    {
        var region = face.Region;
        bool staticOnly = structuralDoors && (frozen || preparing);
        // A forward search starts on a proven island. Following a valid edge
        // proves its destination without flooding every island in the next tile.
        Region Neighbor(RegionKey key) => Geometry(key, shape);
        if (!upstream) foreach (var n in face.Neighbors)
        {
            var edge = new Portal(region.ToWorld(n.Edge.A),region.ToWorld(n.Edge.B));
            yield return new(n.Face, edge, edge.Middle);
        }
        if (region.Key.Hull is Hull hull)
        {
            IEnumerable<Gap> gaps = staticOnly ? bakedPassages.GetValueOrDefault(hull) ?? [] : hull.ConnectedGaps;
            foreach (var gap in gaps)
            {
                if (staticOnly && !gap.IsRoomToRoom) { continue; }
                bool usable = structuralDoors && gap.ConnectedDoor != null &&
                    (region.RequiresDockingAccess || HiddenInteriorDoor(gap))
                    ? DockingOpening(gap,gapWidth,shape) : Usable(gap,gapWidth,shape,ignoreDoorAccess);
                if (!usable) { continue; }
                var peer = upstream || gap.IsRoomToRoom ? gap.linkedTo.OfType<Hull>().FirstOrDefault(h => h != hull) : null;
                Hull from = upstream ? peer ?? hull : hull;
                if (gap.IsRoomToRoom && peer != null && peer.Submarine == hull.Submarine)
                {
                    foreach (var band in PassageOverlaps(face,gap,Neighbor(RegionKey.Room(peer))))
                    {
                        if (staticOnly) { yield return band; }
                        else { foreach (var point in PassagePoints(face,band,shape)) { yield return point; } }
                    }
                }
                var crossing = ThroughGap(face, gap, from, shape);
                if (crossing.HasValue) { yield return crossing.Value; }
            }
            // Adjacent hull rectangles can split one open room without having a Gap entity.
            foreach (var other in AdjacentRooms(hull))
            {
                foreach (var c in Seams(face, Neighbor(RegionKey.Room(other))))
                {
                    bool covered = false;
                    foreach (var gap in hull.ConnectedGaps)
                    {
                        if (!gap.linkedTo.Contains(other))
                        {
                            // A thin third hull can fill the hatch frame while the
                            // gap links the decks directly. Entering that hull must
                            // operate the same hatch, even when approaching from below.
                            if (!FillsHatch(gap,other)) { continue; }
                            covered = true;
                            if (Usable(gap,gapWidth,shape,ignoreDoorAccess) &&
                                ClipOpening(c.Edge,gap,shape,out var entry))
                            { yield return new(c.To,entry,entry.Middle,gap); }
                            continue;
                        }
                        if (!CoversSeam(gap,c.Edge,shape)) { continue; }
                        covered = true;
                        // A stair can cross a wide open stairwell far from the
                        // center of its Gap. Use the shared part of the opening.
                        // Doors still require their actionable center crossing.
                        if (gap.ConnectedDoor == null && Usable(gap,gapWidth,shape) &&
                            ClipOpening(c.Edge,gap,shape,out var opening))
                        { yield return new(c.To,opening,opening.Middle,gap); }
                    }
                    if (!covered) { yield return c; }
                }
            }
        }
        else
        {
            var k = region.Key;
            if (k.IsOcean) foreach (var (dx, dy) in Directions)
            {
                var neighbor = new RegionKey(null, k.X + dx, k.Y + dy);
                if (!InBounds(neighbor, start, end)) { continue; }
                if (!region.Boundary.Any(e => e.Face == face && TileSide(e.Edge, k, dx, dy))) { continue; }
                foreach (var c in Seams(face, Neighbor(neighbor))) { yield return c; }
            }
            if (staticOnly) { yield break; }
            foreach (var crossing in ShellCrossings(face,shape)) { yield return crossing; }
            if (shape.Character && OutsideGaps(k, shape) is { } gaps)
            {
                foreach (var (gap, inside) in gaps)
                {
                    if (!Usable(gap, gapWidth, shape, ignoreDoorAccess)) { continue; }
                    var c = ThroughGap(face, gap, inside, shape);
                    if (c.HasValue) { yield return c.Value; }
                }
            }
        }
    }

    private static readonly (int, int)[] Directions = [(1, 0), (-1, 0), (0, 1), (0, -1)];
    [ThreadStatic] private static List<float>? segmentCuts;
    [ThreadStatic] private static List<(float Start,float End)>? faceIntervals;
    // A helm may skip a nearby corner only when the whole vessel fits along the
    // shortcut. Each triangle clips a line interval in configuration space.
    internal bool SegmentFits(Vector2 a, Vector2 b, AgentShape shape, List<Region>? traversed = null)
    {
        using var timing = new SimulationTime.Section();
        if (ExteriorObstacles.Blocked(a,b,shape)) { return false; }
        if (a == b)
        { return !OceanClearanceBlocked(a,b,shape,null) && Geometry(RegionKey.Ocean(a),shape).Project(a,0.1f).Face != null; }
        var cuts = segmentCuts ??= new();
        cuts.Clear(); cuts.Add(0); cuts.Add(1);
        void GridCuts(float u, float v)
        {
            if (u == v) { return; }
            int size = RegionKey.TileSize;
            for (int i = (int)Math.Floor(Math.Min(u, v) / size) + 1; i * size < Math.Max(u, v); i++)
            { cuts.Add((i * size - u) / (v - u)); }
        }
        GridCuts(a.X, b.X); GridCuts(a.Y, b.Y); cuts.Sort();
        for (int i = 1; i < cuts.Count; i++)
        {
            if (cuts[i] - cuts[i - 1] < 0.000001f) { continue; }
            Vector2 p = Vector2.Lerp(a, b, cuts[i - 1]), q = Vector2.Lerp(a, b, cuts[i]);
            if (OceanClearanceBlocked(p,q,shape,null)) { return false; }
            var region = Geometry(RegionKey.Ocean((p + q) / 2), shape);
            if (traversed != null && (traversed.Count == 0 || traversed[^1] != region)) { traversed.Add(region); }
            var intervals = faceIntervals ??= new();
            intervals.Clear();
            foreach (var face in region.RawFaces)
            {
                if (face.Clip(p,q,out float lo,out float hi)) { intervals.Add((lo,hi)); }
            }
            if (!MeshMath.CoversSegment(intervals)) { return false; }
        }
        return true;
    }
    private bool InBounds(RegionKey k, Vector2 start, Vector2 end)
    {
        if (SeaBounds is { } bounds) { return bounds.Contains(k.X, k.Y); }
        int size = RegionKey.TileSize;
        if (Level.Loaded is Level l) { return InLevelSeaBounds(k, l); }
        return k.X >= Math.Floor(Math.Min(start.X, end.X) / size) - 2 && k.X <= Math.Floor(Math.Max(start.X, end.X) / size) + 2 &&
               k.Y >= Math.Floor(Math.Min(start.Y, end.Y) / size) - 2 && k.Y <= Math.Floor(Math.Max(start.Y, end.Y) / size) + 2;
    }

    internal static bool Adjacent(Rectangle a, Rectangle b)
    {
        int width = Math.Min(a.Right,b.Right) - Math.Max(a.Left,b.Left);
        int height = Math.Min(a.Y,b.Y) - Math.Max(a.Y-a.Height,b.Y-b.Height);
        return width >= 0 && height >= 0 && (width > 0 || height > 0);
    }

    internal static bool FillsHatch(Gap gap, Hull room)
    {
        if (!gap.IsRoomToRoom || gap.IsHorizontal || gap.ConnectedDoor == null ||
            gap.Submarine != room.Submarine) { return false; }
        var opening = gap.Rect;
        var bounds = room.Rect;
        return bounds.Y > gap.ConnectedDoor.Item.Position.Y && bounds.Y - bounds.Height < gap.ConnectedDoor.Item.Position.Y &&
            bounds.Left >= opening.Left && bounds.Right <= opening.Right &&
            bounds.Y <= opening.Y && bounds.Y - bounds.Height >= opening.Y - opening.Height;
    }

    private static bool CoversSeam(Gap gap, Portal edge, AgentShape shape)
    {
        var r = gap.WorldRect;
        return Math.Max(edge.A.X, edge.B.X) >= r.Left - shape.Right - 2 && Math.Min(edge.A.X, edge.B.X) <= r.Right - shape.Left + 2 &&
               Math.Max(edge.A.Y, edge.B.Y) >= r.Y - r.Height - shape.Top - 2 && Math.Min(edge.A.Y, edge.B.Y) <= r.Y - shape.Bottom + 2;
    }

    internal static bool ClipOpening(Portal edge, Gap gap, AgentShape shape, out Portal opening)
    {
        opening = default;
        var (lo,hi) = OpeningLimits(gap,shape);
        float a = gap.IsHorizontal ? edge.A.Y : edge.A.X;
        float b = gap.IsHorizontal ? edge.B.Y : edge.B.X;
        if (hi <= lo || Math.Abs(b-a) < 0.01f) { return false; }
        float t1 = (lo-a)/(b-a), t2 = (hi-a)/(b-a);
        float start = Math.Max(0,Math.Min(t1,t2)), end = Math.Min(1,Math.Max(t1,t2));
        if ((end-start)*Math.Abs(b-a) < 1) { return false; }
        opening = new(Vector2.Lerp(edge.A,edge.B,start),Vector2.Lerp(edge.A,edge.B,end));
        return true;
    }

    private static bool TileSide(Portal p, RegionKey k, int dx, int dy)
    {
        int line = (dx != 0 ? k.X + (dx > 0 ? 1 : 0) : k.Y + (dy > 0 ? 1 : 0)) * RegionKey.TileSize;
        return dx != 0 ? p.A.X == line && p.B.X == line : p.A.Y == line && p.B.Y == line;
    }

    private static IEnumerable<Crossing> Seams(Face face, Region other)
    {
        foreach (var a in face.Region.Boundary)
        {
            if (a.Face != face) { continue; }
            foreach (var b in other.Boundary)
            {
                if (MeshMath.Overlap(a.Edge.Offset(face.Region.Offset), b.Edge.Offset(other.Offset), out var shared))
                { yield return new(b.Face, shared, shared.Middle); }
            }
        }
    }

    // An invisible door can mark an open seam between rooms. Bots cannot
    // operate it, so only accept it while the game considers it traversable.
    internal static bool HiddenInteriorDoor(Gap gap) =>
        gap.IsRoomToRoom && gap.ConnectedDoor?.Item.IsHidden == true;

    // HiddenInGame also occurs on open seams between the Hulls of one room.
    // It must not grant access to a hidden door, wall breach or exterior gap.
    private static bool OpenRoomSeam(Gap gap) =>
        gap.IsRoomToRoom && !gap.Removed && !gap.IsDisabled && !gap.IsHiddenByLinkedEntity && !gap.IsDiagonal &&
        gap.ConnectedDoor == null && gap.ConnectedWall == null && gap.Open >= 1 &&
        gap.linkedTo[0] is Hull { Removed: false, IsDisabled: false } a &&
        gap.linkedTo[1] is Hull { Removed: false, IsDisabled: false } b &&
        a != b && a.Submarine != null && a.Submarine == b.Submarine && gap.Submarine == a.Submarine;

    private static bool HiddenGap(Gap gap) => gap.IsHidden && !(gap.HiddenInGame && OpenRoomSeam(gap));

    internal static bool HiddenPassage(Gap gap) => HiddenGap(gap) ||
        gap.ConnectedDoor is { Item.IsHidden: true } door && (!gap.IsRoomToRoom || !door.CanBeTraversed);

    internal static bool DockingOpening(Gap gap, float size, AgentShape shape) =>
        !gap.Removed && !gap.IsDisabled && !gap.IsHidden &&
        gap.CanFitThrough(Math.Max(size,shape.RequiredOpening(gap))) &&
        (gap.ConnectedDoor != null || OpenBreach(gap));

    internal bool IsSealedByDoors(Region region, AgentShape shape, float width)
    {
        if (!frozen || region.Key.Hull is not Hull room || dockingRooms.ContainsKey(room)) { return false; }
        bool deniedDoor = false;
        foreach (var gap in room.ConnectedGaps)
        {
            if (Usable(gap,width,shape)) { return false; }
            deniedDoor |= gap.ConnectedDoor != null && Usable(gap,width,shape,ignoreDoorAccess:true);
        }
        // Adjacent hulls may share an open seam without a corresponding gap entity.
        return deniedDoor && !region.HeightVariant && !region.HasOpenSeam;
    }

    internal static bool Usable(Gap gap, float size, AgentShape shape = default, bool ignoreDoorAccess = false)
    {
        if (gap.Removed || gap.IsDisabled || HiddenPassage(gap)) { return false; }
        float required = Math.Max(size,shape.RequiredOpening(gap));
        if (!gap.CanFitThrough(required) && (!shape.Character || !gap.IsHorizontal || PlannedOpening(gap,shape).Height <= required))
        { return false; }
        if (Instance.preparing) { return true; }
        if (gap.ConnectedDoor is Door door)
        {
            if (door.Impassable) { return false; }
            if (ignoreDoorAccess || shape.Actor == null) { return true; }
            if (door.CanBeTraversed)
            {
                Instance.ClearDoorFailure(shape.Actor,door);
                return true;
            }
            return Instance.DoorAllowed(door,shape.Actor) ||
                shape.PlanStackCuts && gap.IsHorizontal && gap.IsRoomToRoom && CanCutSection(door,shape.Actor);
        }
        return OpenBreach(gap);
    }

    internal static bool OpenBreach(Gap gap)
    {
        if (gap.Open <= 0.05f) { return false; }
        if (gap.ConnectedWall is not Structure wall) { return true; }
        int section = wall.FindSectionIndex(gap.Position);
        if (section >= 0 && wall.Sections[section].gap == gap) { return wall.SectionBodyDisabled(section); }
        return wall.Sections.Any(s => s.gap == gap && s.damage >= wall.MaxHealth);
    }

    private sealed class DoorPermissions
    {
        internal readonly Dictionary<Door,(double Tick,bool Allowed)> Doors = new();
        internal readonly Dictionary<Door,double> RetryAfter = new();
        internal Door? WaitingFor;
        internal double WaitUntil, LastNear;
        internal double Checked = -1;
        internal long Revision;
    }
    private readonly Dictionary<Character,DoorPermissions> doorAccess = new();
    // A closed door may be driven by arbitrary wiring. Only a failed attempt
    // at the actual opening can rule it out for this crew member.
    internal const double DoorResponseTime = 5;
    private const double DoorRetryDelay = 15;

    internal bool WaitForDoor(Character actor, Door door)
    {
        if (!doorAccess.TryGetValue(actor,out var access)) { doorAccess[actor] = access = new(); }
        double now = Timing.TotalTimeUnpaused;
        if (access.WaitingFor != door || now - access.LastNear > 0.5)
        {
            access.WaitingFor = door;
            access.WaitUntil = now + DoorResponseTime;
        }
        access.LastNear = now;
        if (now < access.WaitUntil) { return true; }
        access.WaitingFor = null;
        access.RetryAfter[door] = now + DoorRetryDelay;
        access.Revision++;
        return false;
    }

    internal void StopWaiting(Character actor)
    {
        if (doorAccess.TryGetValue(actor,out var access)) { access.WaitingFor = null; }
    }

    private void ClearDoorFailure(Character actor, Door door)
    {
        if (doorAccess.TryGetValue(actor,out var access) && access.RetryAfter.Remove(door))
        { access.Revision++; }
    }

    internal bool DoorAllowed(Door door, Character actor)
    {
        if (actor.AIController is HumanAIController)
        {
            if (!doorAccess.TryGetValue(actor,out var state) ||
                !state.RetryAfter.TryGetValue(door,out double retry)) { return true; }
            if (!door.CanBeTraversed && Timing.TotalTimeUnpaused < retry) { return false; }
            ClearDoorFailure(actor,door);
            return true;
        }
        if (!doorAccess.TryGetValue(actor,out var access)) { doorAccess[actor] = access = new(); }
        bool cached = access.Doors.TryGetValue(door,out var entry);
        if (cached && entry.Tick == Timing.TotalTime) { return entry.Allowed; }
        bool allowed = CheckDoor(door, actor);
        if (cached && allowed != entry.Allowed) { access.Revision++; }
        access.Doors[door] = (Timing.TotalTime,allowed);
        return allowed;
    }

    // Keep the button predicate's closure off the cache-hit path.
    internal static bool CanReachControl(bool walk,bool indoor,float water,float surface,float height) =>
        walk || !indoor || water > 0 && height < surface;

    internal static bool CheckDoor(Door door, Character actor, Vector2? approach = null)
    {
        var manager = actor.AIController switch
            {
                EnemyAIController enemy => enemy.PathSteering,
                HumanAIController human => human.PathSteering,
                _ => null
            };
        bool hasButton = false;
        bool ButtonAccessible(Controller button)
        {
            var room = button.Item.CurrentHull;
            if (!CanReachControl(actor.AnimController.CanWalk,room != null,room?.WaterVolume ?? 0,
                room?.WorldSurface ?? 0,button.Item.WorldPosition.Y)) return false;
            var offset = button.Item.WorldPosition - door.Item.WorldPosition;
            if (button.Item.IsHidden || offset.LengthSquared() > MathF.Pow(button.Item.InteractDistance + manager!.GetColliderLength(),2) ||
                !ISpatialEntity.IsTargetVisible(button.Item,door.Item)) { return false; }
            // Connectivity is bidirectional. Only a directed query supplies
            // the approach, using the same side rule as GetSingleNodePenalty.
            if (approach is Vector2 from)
            {
                var delta = from-door.Item.WorldPosition;
                if (Math.Sign(door.IsHorizontal ? offset.Y : offset.X) != Math.Sign(door.IsHorizontal ? delta.Y : delta.X) &&
                    door.Item.GetDirectlyConnectedComponent<MotionSensor>()?.TriggersOn(actor) != true) { return false; }
            }
            hasButton = true;
            return true;
        }
        bool allowed = manager?.CanAccessDoor(door,ButtonAccessible) == true;
        // Vanilla also returns true when there is no controller at all.
        // A crew route may only promise a closed door if it has a manual
        // action. Otherwise the search can still end at its near side.
        if (allowed && NavigationSettings.Crew && actor.AIController is HumanAIController && !door.CanBeTraversed)
        {
            allowed = hasButton || door.HasIntegratedButtons && (door.ToggleWhenClicked ||
                door.Item.Connections?.Any(static c => c.Name == "activate_out" && c.Recipients.Count > 0) == true);
        }
        return allowed;
    }

    internal long DoorRevision(Character? actor)
    {
        if (actor == null || !doorAccess.TryGetValue(actor,out var access)) { return 0; }
        if (access.Checked == Timing.TotalTime) { return access.Revision; }
        access.Checked = Timing.TotalTime;
        foreach (var door in access.RetryAfter.Keys)
        {
            if (door.Item.Removed || door.CanBeTraversed || Timing.TotalTimeUnpaused >= access.RetryAfter[door])
            {
                ClearDoorFailure(actor,door);
            }
        }
        foreach (var door in access.Doors.Keys)
        {
            if (door.Item.Removed) { access.Doors.Remove(door); access.Revision++; }
            else { DoorAllowed(door,actor); }
        }
        return access.Revision;
    }

    internal void Forget(Character actor)
    {
        doorAccess.Remove(actor);
        if (frozen) { return; }
        foreach (var shape in reachMaps.Keys.Where(k => k.Actor == actor).ToArray()) { reachMaps.Remove(shape); }
        foreach (var shape in outsideGaps.Keys.Where(k => k.Actor == actor).ToArray()) { outsideGaps.Remove(shape); }
    }

    internal static Vector2 OutsidePoint(Gap gap, Hull h, AgentShape shape)
    {
        Vector2 d = gap.WorldPosition - h.WorldPosition;
        Vector2 axis = gap.IsHorizontal ? new(Math.Sign(d.X), 0) : new(0, Math.Sign(d.Y));
        float margin = gap.IsHorizontal ? shape.Right + gap.Rect.Width / 2 : shape.Top + gap.Rect.Height / 2;
        return gap.WorldPosition + axis * (margin + 8);
    }

#if DEBUG
    // Keep the original two-argument entry point for docking probes.
    private Dictionary<Gap,PassageAnchor> PassageAnchors(Region room, AgentShape _) => GetPassageAnchors(room);
#endif

    private Dictionary<Gap,PassageAnchor> GetPassageAnchors(Region room)
    {
        var passages = room.Passages;
        if (room.PassagesPrepared || room.Key.Hull is not Hull hull) { return passages; }
        var shape = MinimumCharacterShape with { StandingOffset = room.WalkOffset };
        foreach (var gap in bakedPassages.GetValueOrDefault(hull) ?? [])
        {
            if (gap.Removed) { continue; }
            PassageBands(room,gap);
            if (gap.IsRoomToRoom && gap.linkedTo.OfType<Hull>().FirstOrDefault(h => h != hull) is Hull other &&
                TraversalAnchor(gap,room,Geometry(RegionKey.Room(other),shape),shape) is { } traversal)
            {
                passages.Add(gap,traversal.Inner);
                continue;
            }
            var portal = GapEntry(gap,hull,room.WalkOffset);
            var point = room.Project(portal,48,(f,_) => f.Allows(shape));
            if (point.Face != null) { passages.Add(gap,new(point.Face,room.ToLocal(point.Point),room.ToLocal(portal))); }
        }
        room.PassagesPrepared = true;
        return passages;
    }

    private static (PassageAnchor Inner, PassageAnchor Outer)? TraversalAnchor(Gap gap, Region room, Region peer, AgentShape shape)
    {
        if (room.Key.Hull is not Hull inside || peer.Key.Hull is not Hull other || inside.Submarine != other.Submarine)
        { return null; }
        // Use the same samples when either hull requests its side of the opening.
        var first = inside.ID < other.ID ? room : peer;
        var second = first == room ? peer : room;
        var a = inside.WorldRect;
        var b = other.WorldRect;
        var opening = gap.WorldRect;
        var center = gap.WorldPosition;
        bool horizontal = gap.IsHorizontal;
        if (horizontal ? a.Center.X > b.Center.X : a.Y > b.Y) { (a,b) = (b,a); }
        // A door may sit away from the boundary between its hulls. Its action
        // node has to stay on the actual opening plane for the door steering.
        float plane = horizontal
            ? Math.Clamp((a.Right + b.Left) * 0.5f,opening.Left,opening.Right)
            : Math.Clamp((a.Y + b.Y - b.Height) * 0.5f,opening.Y - opening.Height,opening.Y);
        float landingTolerance = 12;
        if (gap.ConnectedDoor != null)
        {
            float doorPlane = horizontal ? center.X : center.Y;
            landingTolerance += Math.Abs(doorPlane-plane);
            plane = doorPlane;
        }
        float min = horizontal ? opening.Y - opening.Height - shape.Low.Y : opening.Left - shape.Low.X;
        float max = horizontal ? opening.Y - shape.High.Y : opening.Right - shape.High.X;
        float best = float.PositiveInfinity;
        Vector2 portal = default;
        (Face? Face, Vector2 Point) inner = default, outer = default;
        if (!horizontal && shape.Climb)
        {
            foreach (var ladder in first.Ladders)
            {
                if (!second.Ladders.Contains(ladder) || ladder.Item.Removed || ladder.Item.IsHidden ||
                    ladder.Item.NonInteractable) { continue; }
                var bounds = ladder.Item.WorldRect;
                float x = ladder.Item.WorldPosition.X;
                Sample(new(x,bounds.Y-bounds.Height),new(x,bounds.Y));
            }
        }
        if (shape.Walk)
        {
            foreach (var (stairs,segment) in first.StairRuns)
            {
                if (stairs.Removed || stairs.IsDisabled || !second.StairRuns.Any(run => run.Stair == stairs)) { continue; }
                Sample(first.ToWorld(segment.A),first.ToWorld(segment.B));
            }
        }
        if (inner.Face == null || outer.Face == null) { return null; }
        return (new(inner.Face,room.ToLocal(inner.Point),room.ToLocal(portal)),
                new(outer.Face,peer.ToLocal(outer.Point),peer.ToLocal(portal)));

        void Sample(Vector2 start, Vector2 end)
        {
            float low = horizontal ? start.X : start.Y;
            float high = horizontal ? end.X : end.Y;
            // The ladder or ramp must continue through the opening.
            if (plane <= Math.Min(low,high) || plane >= Math.Max(low,high)) { return; }
            var at = Vector2.Lerp(start,end,(plane-low)/(high-low));
            float across = horizontal ? at.Y : at.X;
            float distance = Vector2.DistanceSquared(at,center);
            if (across < min || across > max || distance >= best) { return; }
            // Only bridge the small gap between the traversable surface and
            // its clipped faces. A distant floor is not a ladder landing.
            var from = first.Project(at,landingTolerance,(f,_) => f.Allows(shape));
            if (from.Face == null) { return; }
            var to = second.Project(at,landingTolerance,(f,_) => f.Allows(shape));
            if (to.Face == null) { return; }
            best = distance;
            portal = at;
            (inner,outer) = room == first ? (from,to) : (to,from);
        }
    }

    private IEnumerable<Crossing> ExteriorPassages(Face from, Gap gap, Hull inside, AgentShape shape)
    {
        var room = Geometry(RegionKey.Room(inside),shape);
        var required = from.Region == room ? from : null;
        foreach (var anchor in SideAnchors(room,gap,shape,required))
        {
            if (ThroughGap(from,gap,inside,shape,anchor) is Crossing exit) { yield return exit; }
        }
    }

    private Crossing? ThroughGap(Face from, Gap gap, Hull inside, AgentShape shape, PassageAnchor? selected = null)
    {
        var hulls = gap.linkedTo.OfType<Hull>();
        Hull? other = hulls.FirstOrDefault(h => h != inside);
        if (gap.IsRoomToRoom && other == null) { return null; }
        if (frozen || preparing)
        {
            var room = Geometry(RegionKey.Room(inside),shape);
            var anchor = selected ?? GetPassageAnchors(room).GetValueOrDefault(gap);
            if (anchor == null) { return null; }
            Vector2 portal = anchor.Portal + room.Offset;
            Face? to;
            Vector2 landing;
            if (other != null)
            {
                var neighbor = Geometry(RegionKey.Room(other),shape);
                if (!GetPassageAnchors(neighbor).TryGetValue(gap,out var peer)) { return null; }
                to = peer.Face; landing = peer.Point + neighbor.Offset;
            }
            else
            {
                Vector2 outside = OutsidePoint(gap,inside,shape);
                if (gap.IsHorizontal) { outside.Y = portal.Y; } else { outside.X = portal.X; }
                if (outside != anchor.ExteriorPosition || anchor.ExteriorShape != Profile(shape))
                {
                    // Only the attachment of an existing portal to the sea moves.
                    RefreshExterior(anchor,outside,shape);
                }
                to = anchor.ExteriorFace; landing = anchor.ExteriorLanding;
            }
            if (to == null || frozen && other == null && ExteriorObstacles.SegmentBlocked(to.Region.Key,portal,landing,shape))
            { return null; }
            if (from == anchor.Face) { return new(to,new(portal,portal),landing,gap); }
            // The outside outline includes the entire hull. Stop the exterior
            // sweep at the clear approach, then use the gap to cross its outline.
            if (from == to && other == null)
            { return new(anchor.Face,new(landing,landing),anchor.Point + room.Offset,gap,Action:true,ArrivalGap:gap); }
            if (from == to) { return new(anchor.Face,new(portal,portal),anchor.Point + room.Offset,gap); }
            return null;
        }
        Vector2 at = GapEntry(gap,inside,RoomLayer(shape).StandingOffset);
        var inner = Geometry(RegionKey.Room(inside), shape);
        if (other != null)
        {
            var neighbor = Geometry(RegionKey.Room(other),shape);
            if (TraversalAnchor(gap,inner,neighbor,shape) is { } traversal)
            {
                var (anchor,peer) = traversal;
                at = inner.ToWorld(anchor.Portal);
                if (from == anchor.Face) { return new(peer.Face,new(at,at),neighbor.ToWorld(peer.Point),gap); }
                if (from == peer.Face) { return new(anchor.Face,new(at,at),inner.ToWorld(anchor.Point),gap); }
                return null;
            }
        }
        var first = inner.Project(at, Math.Max(48, shape.Top + 20), (f,_) => f.Allows(shape));
        Vector2 outPoint = other == null ? OutsidePoint(gap, inside, shape) : at;
        var outer = Geometry(other == null ? RegionKey.Ocean(outPoint) : RegionKey.Room(other), shape);
        var second = outer.Project(outPoint, Math.Max(48, shape.Top + 20), (f,_) => f.Allows(shape));
        if (first.Face == null || second.Face == null) { return null; }
        if (from == first.Face) { return new(second.Face, new(at, at), second.Point, gap); }
        if (from == second.Face) { return new(first.Face, new(at, at), first.Point, gap); }
        return null;
    }

    private void RefreshExterior(PassageAnchor anchor,Vector2 outside,AgentShape shape)
    {
        var key=OpenWaterKey(outside,shape,anchor.Face.Region.Key.Hull?.Submarine);
        var projected = Geometry(key,shape).ProjectFor(shape,outside,Math.Max(48,shape.Top+20),(_,_) => true);
        anchor.ExteriorPosition = outside;
        anchor.ExteriorShape = Profile(shape);
        anchor.ExteriorFace = projected.Face;
        anchor.ExteriorLanding = projected.Point;
    }

    internal static Vector2 GapEntry(Gap gap, Hull inside, int height)
    {
        Vector2 at = gap.WorldPosition;
        if (gap.IsHorizontal && inside.WorldSurface < at.Y)
        { at.Y = gap.WorldRect.Y - gap.Rect.Height + height; }
        return at;
    }
}
