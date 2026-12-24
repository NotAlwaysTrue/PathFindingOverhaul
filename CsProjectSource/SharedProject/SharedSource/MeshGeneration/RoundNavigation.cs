using System.Diagnostics;
using Barotrauma;
using Barotrauma.Items.Components;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class NavigationWorld
{
    private readonly Dictionary<AgentShape,ReachMap> bakedReach = new();
    private readonly Dictionary<Hull, Gap[]> bakedPassages = new();
    private readonly List<(Door Door, bool Traversable)> hiddenInteriorDoors = new();

    // Static exits retain the opening. Only the cached reachability from
    // spawns depends on the state of a hidden interior door.
    private void RefreshHiddenDoors()
    {
        bool changed = false;
        for (int i = 0; i < hiddenInteriorDoors.Count; i++)
        {
            var (door, traversable) = hiddenInteriorDoors[i];
            if (door.CanBeTraversed == traversable) { continue; }
            hiddenInteriorDoors[i] = (door, door.CanBeTraversed);
            changed = true;
        }
        if (!changed) { return; }
        foreach (var profile in bakedReach.Keys)
        {
            if (profile.Character) { bakedReach.Remove(profile); }
        }
    }

    private readonly Dictionary<DockingPort,(Hull Hull,Gap Gap)> dockingAnchors = new();
    private readonly Dictionary<Hull,List<DockingPort>> dockingRooms = new();
    private static (Hull Room, Gap Gap)? DockingEntrance(DockingPort port) =>
        !port.Item.Removed && port.Door?.LinkedGap is Gap gap &&
        gap.linkedTo.OfType<Hull>().FirstOrDefault(h =>
            h.Submarine == port.Item.Submarine && h.ShouldBeSaved && !h.Removed) is Hull room
            ? (room,gap) : null;

    private (Hull Hull,Gap Gap)? DockPeer(DockingPort port,AgentShape shape,float width)
    {
        if (port.DockingTarget is not { } other || DockingRoute.MiddleOpening(port,other) is not Gap middle ||
            !Usable(middle,width,shape) ||
            !dockingAnchors.TryGetValue(other,out var peer) || !Usable(dockingAnchors[port].Gap,width,shape) ||
            !Usable(peer.Gap,width,shape)) { return null; }
        return peer;
    }
    private bool frozen;
    private bool preparing;
    internal bool Frozen => frozen;

    // Cross-room drops and seams are indexed with the baked passages. Exterior,
    // docking and breach connections can acquire new entry points at runtime.
    internal bool HasOnlyBakedEntrances(Region room) => breachedWalls.Count == 0 && IsBakedInterior(room);

    // Expansion needs outgoing edges only. A breach elsewhere must not send
    // every triangle through the dynamic docking and passage iterators.
    // Keep the separate, conservative room-wide test for the return bound.
    internal bool HasOnlyBakedExits(Face face, AgentShape shape) =>
        IsBakedInterior(face.Region) && (breachedWalls.Count == 0 ||
            GetBreachIndex(shape)?.Faces.ContainsKey(face) != true);

    private bool IsBakedInterior(Region room)
    {
        if (!frozen || room.HeightVariant && !room.PassagesPrepared || room.Key.Hull is not Hull hull ||
            dockingRooms.ContainsKey(hull) || !bakedPassages.ContainsKey(hull)) { return false; }
        foreach (var gap in room.Openings.Keys)
        {
            if (!gap.IsRoomToRoom) { return false; }
        }
        return true;
    }
    private Submarine? editorTestSub;
    internal bool IsEditorTest => editorTestSub != null;
    private const int ExteriorPaddingInVesselLengths = 5;
    internal readonly record struct TileBounds(int Left,int Bottom,int Right,int Top)
    {
        internal bool Contains(int x, int y) => x >= Left && x <= Right && y >= Bottom && y <= Top;
    }
    internal TileBounds? SeaBounds { get; private set; }
    private AgentShape? crewShape;
    internal AgentShape CrewShape => crewShape ??= LoadCrewShape();
#if DEBUG
    internal AgentShape? CrewCrouchShape => CrewShape.Crouching();
#endif

    private static HumanRagdollParams? LoadCrewRagdoll()
    {
        var human = CharacterPrefab.HumanPrefab;
        return human == null ? null : RagdollParams.GetDefaultRagdollParams<HumanRagdollParams>(
            human.Identifier,human.ConfigElement.Element,human.ContentPackage);
    }

    private static AgentShape LoadCrewShape()
    {
        if (LoadCrewRagdoll() is not { } crew || crew.Colliders.FirstOrDefault() is not { } standing)
        { return AgentShape.Swimmer(32,64) with { StandingOffset = (int)WayPoint.WayPointHeightFromFloor }; }
        var shape = AgentShape.ForCollider(standing) with { Species = CharacterPrefab.HumanPrefab!.Identifier };
        if (crew.Colliders.Skip(1).FirstOrDefault() is not { } crouch) { return shape; }
        var collider = AgentShape.ForCollider(crouch);
        return shape with { Crouch = new(collider.Right,collider.Top,collider.StandingOffset) };
    }
    private static readonly Region EmptyRegion = new(default,default,empty:true);
    internal double PreparationMilliseconds { get; private set; }
    internal double IndexMilliseconds { get; private set; }
    internal double CompileWaitMilliseconds { get; private set; }
    internal int PreparedProfiles { get; private set; }

    private static AgentShape Profile(AgentShape shape) => shape with { Actor = null, PlanStackCuts = false };
    private static readonly AgentShape MinimumCharacterShape = AgentShape.Swimmer(0,0);
    private readonly HashSet<AgentShape> bakedHelms = new();

    // A changed docking envelope or a late-spawned vessel also uses the point mesh.
    // Its current footprint is still checked at query time.
    private AgentShape MeshShape(AgentShape shape) =>
        shape.Character || frozen && !bakedHelms.Contains(shape) ? MinimumCharacterShape : shape;

    // Point topology depends only on the center height. Keep collider width, species and
    // selective passability in the query. Hull-less tiles keep sharing the ocean mesh.
    private AgentShape RoomLayer(AgentShape shape) => MinimumCharacterShape with
    {
        StandingOffset = shape.WalkOffset > 0 ? shape.WalkOffset : CrewShape.StandingOffset
    };

    internal void PrepareRound()
    {
        if (!NavigationSettings.Core || Level.Loaded is not Level loaded) { return; }
        if (frozen && level == loaded) { return; }
        PrepareMeshes(loaded,null,LevelSeaBounds(loaded));
    }

    private static TileBounds LevelSeaBounds(Level level)
    {
        int size = RegionKey.TileSize;
        float margin = ExteriorPaddingInVesselLengths * (Submarine.MainSub?.Borders.Width ?? 0);
        return new(Math.Min(-1, (int)Math.Floor(-margin / size)), (int)Math.Ceiling(level.BottomPos / (double)size) - 1,
            (int)Math.Floor((level.Size.X + margin) / size), level.Size.Y / size);
    }

    internal bool InLevelSeaBounds(RegionKey key, Level level) => (SeaBounds ?? LevelSeaBounds(level)).Contains(key.X, key.Y);

#if CLIENT
    internal void PrepareEditorTest(Submarine main)
    {
        if (!NavigationSettings.Core || frozen && editorTestSub == main) { return; }
        var low = main.WorldPosition;
        var high = low;
        foreach (var sub in Submarine.Loaded)
        {
            var r = sub.Borders;
            low = Vector2.Min(low,sub.WorldPosition+new Vector2(r.Left,r.Y-r.Height));
            high = Vector2.Max(high,sub.WorldPosition+new Vector2(r.Right,r.Y));
        }
        // The editor test has open water in every direction.
        var margin = new Vector2(Math.Max(2 * RegionKey.TileSize, ExteriorPaddingInVesselLengths * main.Borders.Width));
        var lo = RegionKey.Ocean(low - margin);
        var hi = RegionKey.Ocean(high + margin);
        PrepareMeshes(null,main,new(lo.X,lo.Y,hi.X,hi.Y));
    }
#endif

    private void PrepareMeshes(Level? loaded,Submarine? testSub,TileBounds bounds)
    {
        NavigationCompilation.Start();
        Clear();
        level = loaded;
        editorTestSub = testSub;
        SeaBounds = bounds;
        preparing = true;
        ExteriorObstacles.PrepareMobile();
        if (loaded != null) { PrepareMovingSurfaces(loaded); }
        foreach (var port in DockingPort.List)
        {
            if (DockingEntrance(port) is not (Hull room, Gap gap)) { continue; }
            dockingAnchors.Add(port,(room,gap));
            if (!dockingRooms.TryGetValue(room,out var ports)) { dockingRooms[room] = ports = []; }
            ports.Add(port);
        }
        foreach (var gap in Gap.GapList)
        {
            if (!gap.Removed && !gap.IsHidden && HiddenInteriorDoor(gap) && gap.ConnectedDoor is Door door)
            { hiddenInteriorDoors.Add((door, door.CanBeTraversed)); }
        }
        foreach (var hull in Hull.HullList)
        {
            bakedPassages.Add(hull,hull.ConnectedGaps.Where(gap => !gap.Removed && !HiddenGap(gap) &&
                (gap.IsRoomToRoom || RegionKey.Room(hull).RequiresDockingAccess || !HiddenPassage(gap))).ToArray());
        }
        var timer = Stopwatch.StartNew();
        // Bake the human layer and retain the underlying room geometry for other heights.
        PrepareProfile(bounds,MinimumCharacterShape);
        foreach (var sub in Submarine.Loaded)
        {
            if (sub.Info.Type != SubmarineType.Player &&
                !Item.ItemList.Any(i => i.Submarine == sub && i.GetComponent<Steering>()?.AutoPilot == true)) { continue; }
            var helm = AgentShape.ForVessel(sub);
            bakedHelms.Add(helm);
            PrepareProfile(bounds,helm);
        }
        PreparationMilliseconds += timer.Elapsed.TotalMilliseconds;
        foreach (var wall in Structure.WallList)
        {
            if (HasBreach(wall)) { breachedWalls.Add(wall); }
        }
        preparing = false;
        frozen = true;
        // Height layers may only reference the frozen support and obstacle snapshot.
        long began = Stopwatch.GetTimestamp();
        PrepareRoundIndexes();
        IndexMilliseconds = Stopwatch.GetElapsedTime(began).TotalMilliseconds;
        CompileWaitMilliseconds = NavigationCompilation.Finish();
        PreparationMilliseconds += IndexMilliseconds + CompileWaitMilliseconds;
    }

    private void PrepareRoundIndexes()
    {
        InvalidateOutsideGaps();
        Navigator.PrepareSearch();
        if (NavigationSettings.Environment)
        {
            foreach (var room in bakedPassages.Keys) { EnvironmentCostWorld.Get(room); }
        }
        var profiles = new HashSet<AgentShape>();
        void Include(AgentShape shape)
        {
            var profile = Profile(shape);
            profiles.Add(profile);
            if (profile.Crouching() is { } low) { profiles.Add(low); }
        }
        Include(CrewShape);
        foreach (var actor in Character.CharacterList)
        {
            if (actor.Removed || actor.AIController is not { } ai ||
                actor.AnimController?.Collider?.FarseerBody == null) { continue; }
            Include(AgentShape.ForCharacter(ai));
        }
        // Only the structural flood depends solely on height. Keep each profile's
        // projected origins and dynamic access separate, and share only during loading.
        foreach (var layer in profiles.GroupBy(RoomLayer))
        {
            HashSet<FaceIsland>? islands = null;
            foreach (var profile in layer)
            {
                if (!bakedReach.ContainsKey(profile))
                { AddProfileOrigins(profile,islands ??= CollectDockingIslands(layer.Key)); }
                _ = ReconnectedVesselRooms(profile);
                _ = OutsideGaps(default,profile);
            }
        }
        PreparedProfiles = profiles.Count;
        if (NavigationSettings.Avoidance) { AvoidanceWorld.Prepare(); }
    }

    private void PrepareProfile(TileBounds bounds, AgentShape shape)
    {
        var regions = new List<Region>();
        for (int y = bounds.Bottom; y <= bounds.Top; y++)
        {
            for (int x = bounds.Left; x <= bounds.Right; x++)
            { regions.Add(Geometry(new(null,x,y),shape)); }
        }
        regions.AddRange(GetShellIndex(shape).Shells.Keys);
        if (shape.Character)
        {
            foreach (var hull in bakedPassages.Keys) { regions.Add(Geometry(RegionKey.Room(hull),shape)); }
            foreach (var room in regions)
            {
                if (room.Key.Hull == null) { continue; }
                PreparePlatformDrops(room);
                foreach (var (from, drops) in room.Drops)
                {
                    foreach (var drop in drops)
                    {
                        if (drop.To.Region != room) { (drop.To.Region.IncomingFaces ??= []).Add(from); }
                    }
                }
                PrepareSwimAnchors(room);
                GetPassageAnchors(room);
            }
        }
        var origin = level?.StartPosition ?? editorTestSub!.WorldPosition;
        foreach (var region in regions)
        {
            foreach (var face in region.RawFaces)
            {
                var exits = StaticExits(face,shape,origin,origin);
                if (region.Key.Hull == null) { continue; }
                foreach (var edge in exits)
                {
                    if (edge.To.Region == region) { continue; }
                    (edge.To.Region.IncomingFaces ??= []).Add(face);
                    if (edge.Gap == null) { region.HasOpenSeam = true; }
                }
            }
        }
        var dockingIslands = CollectDockingIslands(shape);
        var map = BuildOriginsForProfile(shape,dockingIslands.Contains);
        var frontier = new Queue<FaceIsland>(map.Known.Keys);
        while (frontier.TryDequeue(out var island))
        {
            foreach (var face in island.Faces)
            {
                foreach (var exit in Crossings(face,shape,shape.Right - shape.Left,map.Origin,map.Origin))
                {
                    if (exit.To.Allows(shape) && exit.To.Island != island &&
                        (!exit.To.Region.RequiresDockingAccess || dockingIslands.Contains(exit.To.Island)) &&
                        map.Known.TryAdd(exit.To.Island,true))
                    { frontier.Enqueue(exit.To.Island); }
                }
            }
        }
        foreach (var island in dockingIslands) { map.Known.TryAdd(island,true); }
#if DEBUG
        foreach (var region in regions)
        {
            foreach (var island in region.Islands)
            {
                island.Reachable |= map.Known.GetValueOrDefault(island);
            }
            region.ReachabilityVersion = map.Revision;
        }
#endif
        map.Complete = true;
        bakedReach[shape] = map;
    }

    private HashSet<FaceIsland> CollectDockingIslands(AgentShape shape)
    {
        HashSet<FaceIsland> reached = [];
        if (shape.Character)
        {
            foreach (var _ in TraceDockingIslands(shape,reached)) { }
        }
        return reached;
    }

    internal IEnumerable<FaceIsland> TraceDockingIslands(AgentShape shape, HashSet<FaceIsland> reached)
    {
        // This is a structural exclusion test. Keep the mesh height, but leave
        // clearance, movement abilities and permission checks to live routes.
        shape = RoomLayer(shape);
        float width = shape.Right - shape.Left;
        var frontier = new Queue<FaceIsland>();
        void Enqueue(Face? face)
        {
            if (face != null && reached.Add(face.Island)) { frontier.Enqueue(face.Island); }
        }

        // Crew can start inside a vessel even if none of its ports provides
        // a path to the crew deck. Airlocks are independent entrances too.
        foreach (var spawn in WayPoint.WayPointList)
        {
            if (!spawn.SpawnType.HasFlag(SpawnType.Human) || spawn.CurrentHull is not Hull hull ||
                !RegionKey.Room(hull).RequiresDockingAccess) { continue; }
            var room = Geometry(RegionKey.Room(RoomAt(hull,spawn.WorldPosition)),shape);
            Enqueue(room.Project(spawn.WorldPosition,hull.Rect.Height).Face);
        }
        foreach (var (hull,gaps) in bakedPassages)
        {
            if (!RegionKey.Room(hull).RequiresDockingAccess) { continue; }
            foreach (var gap in gaps)
            {
                if (gap.IsRoomToRoom || !DockingOpening(gap,width,shape)) { continue; }
                var room = Geometry(RegionKey.Room(hull),shape);
                if (GetPassageAnchors(room).TryGetValue(gap,out var anchor)) { Enqueue(anchor.Face); }
            }
        }
        foreach (var port in DockingPort.List)
        {
            if (DockingEntrance(port) is not (Hull room, Gap gap) || !DockingOpening(gap,width,shape)) { continue; }
            var region = Geometry(RegionKey.Room(room),shape);
            if (!region.RequiresDockingAccess) { continue; }
            var face = GetPassageAnchors(region).TryGetValue(gap,out var anchor)
                ? anchor.Face
                : region.Project(GapEntry(gap,room,region.WalkOffset),Math.Max(48,shape.Top + 20),(f,_) => f.Allows(shape)).Face;
            Enqueue(face);
        }
        while (frontier.TryDequeue(out var island))
        {
            foreach (var face in island.Faces)
            {
                var frame = face.Region.Key.Frame;
                var center = face.Region.ToWorld(face.Center);
                var exits = frozen || preparing ? StaticExits(face,shape,center,center) :
                    ComputeCrossings(face,shape,width,center,center,false,structuralDoors:true);
                if (face.Region.Platforms != null)
                {
                    PreparePlatformDrops(face.Region);
                    if (face.Region.Drops.TryGetValue(face,out var drops))
                    {
                        foreach (var drop in drops) { Enqueue(drop.To); }
                    }
                }
                foreach (var exit in exits)
                {
                    if (exit.To.Region.Key.Hull?.Submarine != frame ||
                        exit.Gap is Gap gap && !DockingOpening(gap,width,shape)) { continue; }
                    Enqueue(exit.To);
                }
            }
            yield return island;
        }
    }
}

[HarmonyPatch(typeof(GameSession),nameof(GameSession.StartRound),typeof(LevelData),typeof(bool))]
internal static class RoundNavigation
{
    static void Prefix()
    {
        NavigationSettings.BeginRound();
        if (NavigationSettings.Core) { NavigationCompilation.Start(); }
    }
    static void Postfix() => NavigationWorld.Instance.PrepareRound();
}
