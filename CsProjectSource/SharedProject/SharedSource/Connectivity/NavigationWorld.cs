using Barotrauma;
using Barotrauma.Items.Components;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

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

    partial void UpdateProbeReachability(Region mesh, AgentShape shape);

    internal Region Get(RegionKey key, AgentShape shape)
    {
        using var timing = new SimulationTime.Section();
        var mesh = Geometry(key, shape);
        UpdateProbeReachability(mesh, shape);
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

    internal void Forget(Character actor)
    {
        doorAccess.Remove(actor);
        if (frozen) { return; }
        foreach (var shape in reachMaps.Keys.Where(k => k.Actor == actor).ToArray()) { reachMaps.Remove(shape); }
        foreach (var shape in outsideGaps.Keys.Where(k => k.Actor == actor).ToArray()) { outsideGaps.Remove(shape); }
    }
}
