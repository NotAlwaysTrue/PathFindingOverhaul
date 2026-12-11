using System.Diagnostics;
using Barotrauma;
using Barotrauma.Items.Components;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal sealed partial class NavigationWorld
{
    private readonly HashSet<AgentShape> preparedProfiles = new();
    private readonly Dictionary<AgentShape,AgentShape?> profileMatches = new();
    private readonly Dictionary<AgentShape,ReachMap> bakedReach = new();
    private readonly ReachMap emptyReach = new() { Complete = true };
    private readonly Dictionary<DockingPort,(Hull Hull,Gap Gap)> dockingAnchors = new();
    private readonly Dictionary<Hull,List<DockingPort>> dockingRooms = new();
    private static (Hull Room, Gap Gap)? DockingEntrance(DockingPort port) =>
        !port.Item.Removed && port.Door?.LinkedGap is Gap gap &&
        gap.linkedTo.OfType<Hull>().FirstOrDefault(h =>
            h.Submarine == port.Item.Submarine && h.ShouldBeSaved && !h.Removed) is Hull room
            ? (room,gap) : null;

    private (Hull Hull,Gap Gap)? DockPeer(DockingPort port,AgentShape shape,float width)
    {
        if (!port.Docked || port.DockingTarget is not { Docked:true } other ||
            !dockingAnchors.TryGetValue(other,out var peer) || !Usable(dockingAnchors[port].Gap,width,shape) ||
            !Usable(peer.Gap,width,shape)) { return null; }
        return peer;
    }
    private bool frozen;
    private bool preparing;
    internal bool Frozen => frozen;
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
    internal AgentShape? CrewCrouchShape => CrewShape.Crouching();

    private static HumanRagdollParams? LoadCrewRagdoll()
    {
        var human = CharacterPrefab.HumanPrefab;
        return human == null ? null : RagdollParams.GetDefaultRagdollParams<HumanRagdollParams>(
            human.Identifier,human.ConfigElement.Element,human.ContentPackage);
    }

    private static AgentShape LoadCrewShape()
    {
        if (LoadCrewRagdoll() is not { } crew || crew.Colliders.FirstOrDefault() is not { } standing)
        { return AgentShape.Swimmer(32,64); }
        var shape = AgentShape.ForCollider(standing) with { Species = CharacterPrefab.HumanPrefab!.Identifier };
        if (crew.Colliders.Skip(1).FirstOrDefault() is not { } crouch) { return shape; }
        var collider = AgentShape.ForCollider(crouch);
        return shape with { Crouch = CrouchClearance.FromSize(collider.Right - collider.Left, collider.Top - collider.Bottom,
            crew.ColliderHeightFromFloor * crew.JointScale) };
    }
    private static readonly Region EmptyRegion = new(default,default,empty:true);
    internal double PreparationMilliseconds { get; private set; }

    private static AgentShape Profile(AgentShape shape) => shape with { Actor = null };
    private AgentShape? BakedProfile(AgentShape requested)
    {
        requested = Profile(requested);
        if (preparedProfiles.Contains(requested)) { return requested; }
        if (profileMatches.TryGetValue(requested,out var match)) { return match; }
        long best = long.MaxValue;
        foreach (var candidate in preparedProfiles)
        {
            if (candidate.Character != requested.Character || candidate.Walk && !requested.Walk ||
                candidate.Climb && !requested.Climb || candidate.Carried && !requested.Carried ||
                candidate.Crouches != requested.Crouches ||
                candidate.Crouch != requested.Crouch && (requested.Crouches || candidate.Crouch != default) ||
                candidate.Species != requested.Species && !candidate.Species.IsEmpty ||
                candidate.Left > requested.Left || candidate.Right < requested.Right ||
                candidate.Bottom > requested.Bottom || candidate.Top < requested.Top) { continue; }
            long area = (long)(candidate.Right-candidate.Left+1)*(candidate.Top-candidate.Bottom+1);
            if (candidate.Walk != requested.Walk || candidate.Climb != requested.Climb) { area += 1L << 40; }
            if (candidate.Crouch != requested.Crouch) { area += 1L << 41; }
            if (area < best) { best = area; match = candidate; }
        }
        return profileMatches[requested] = match;
    }

    internal void PrepareRound()
    {
        if (Level.Loaded is not Level loaded) { return; }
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
        if (frozen && editorTestSub == main) { return; }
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
        var profiles = new HashSet<AgentShape>
        {
            CrewShape, AgentShape.Swimmer(0,0), AgentShape.Swimmer(32,64), new(0,0,0,0,false,null)
        };
        foreach (var actor in Character.CharacterList)
        {
            if (!actor.Removed && actor.AIController is AIController ai)
            {
                var shape = AgentShape.ForCharacter(ai);
                profiles.Add(Profile(shape));
                var gapShape = AgentShape.ForCharacter(ai,ai.MinGapSize);
                profiles.Add(Profile(gapShape));
                if (shape.Crouching() is AgentShape crouch) { profiles.Add(Profile(crouch)); }
                if (gapShape.Crouching() is AgentShape gapCrouch) { profiles.Add(Profile(gapCrouch)); }
            }
        }
        // A crew member can spawn after the mesh is frozen.
        if (CrewCrouchShape is AgentShape crewCrouch) { profiles.Add(crewCrouch); }
        foreach (var sub in Submarine.Loaded)
        {
            if (sub.Info.Type != SubmarineType.Player &&
                !Item.ItemList.Any(i => i.Submarine == sub && i.GetComponent<Steering>()?.AutoPilot == true)) { continue; }
            var vesselBounds = sub.GetDockedBorders();
            profiles.Add(new(vesselBounds.Left,vesselBounds.Y - vesselBounds.Height,vesselBounds.Right,vesselBounds.Y,false,sub));
        }
        // Late spawns and mod callers select a precomputed envelope that contains
        // their collider. They cannot allocate a new mesh during gameplay.
        for (int size = 16; size <= RegionKey.TileSize * 2; size *= 2)
        {
            var swimmer = AgentShape.Swimmer(size,size) with { Walk = false, Climb = false };
            profiles.Add(swimmer);
            if (size <= 256)
            {
                profiles.Add(swimmer with { Walk = true, Climb = true });
                profiles.Add(swimmer with { Walk = true });
            }
            profiles.Add(swimmer with { Character = false });
        }
        var timer = Stopwatch.StartNew();
        foreach (var shape in profiles.Where(p => p.Character && !p.Crouches).ToArray())
        {
            profiles.Add(shape with { Walk=false, Climb=false });
            profiles.Add(shape with { Walk=true, Climb=false });
            profiles.Add(shape with { Walk=false, Climb=true });
            profiles.Add(shape with { Walk=true, Climb=true });
        }
        foreach (var profile in profiles)
        {
            if (preparedProfiles.Add(profile)) { PrepareProfile(bounds,profile); }
        }
        PreparationMilliseconds += timer.Elapsed.TotalMilliseconds;
        foreach (var wall in Structure.WallList)
        {
            if (HasBreach(wall)) { breachedWalls.Add(wall); }
        }
        preparing = false;
        frozen = true;
    }

    private void PrepareProfile(TileBounds bounds, AgentShape shape)
    {
        var regions = new List<Region>();
        for (int y = bounds.Bottom; y <= bounds.Top; y++)
        {
            for (int x = bounds.Left; x <= bounds.Right; x++)
            { regions.Add(Geometry(new(null,x,y),shape)); }
        }
        PrepareShells(shape,regions);
        if (shape.Character)
        {
            foreach (var hull in Hull.HullList)
            {
                var room = Geometry(RegionKey.Room(hull),shape);
                regions.Add(room);
                var passages = room.PassagesFor(shape);
                foreach (var gap in hull.ConnectedGaps)
                {
                    if (gap.Removed || gap.IsHidden || !room.RequiresDockingAccess && HiddenPassage(gap) ||
                        passages.ContainsKey(gap)) { continue; }
                    var portal = GapEntry(gap,hull);
                    var projected = room.Project(portal,Math.Max(48,shape.Top+20),(f,_) => f.Allows(shape),raw:true);
                    if (projected.Face == null) { continue; }
                    var anchor = new PassageAnchor(projected.Face,projected.Point-room.Offset,portal-room.Offset);
                    passages.Add(gap,anchor);
                    if (gap.IsRoomToRoom) { continue; }
                    RefreshExterior(anchor,OutsidePoint(gap,hull,shape),shape);
                    if (room.FixedRoom && anchor.ExteriorFace is Face sea)
                    {
                        var entrances = sea.Region.FixedEntrances ??= new();
                        if (!entrances.TryGetValue(sea,out var doors)) { entrances[sea] = doors = []; }
                        if (!doors.Contains((gap,hull))) { doors.Add((gap,hull)); }
                    }
                }
            }
        }
        var origin = level?.StartPosition ?? editorTestSub!.WorldPosition;
        foreach (var region in regions)
        {
            foreach (var face in region.RawFaces)
            {
                ref var exits = ref face.ExitsFor(shape);
                if (exits != null) { continue; }
                exits = ComputeCrossings(face,shape,shape.Right-shape.Left,origin,origin,false,structuralDoors:true)
                    .Where(c => (c.To.Region.Key.Hull == null) == (region.Key.Hull == null) &&
                        c.To.Region.Key.Frame == region.Key.Frame && c.To.Region.Key.Surface == region.Key.Surface)
                    .Select(c => c with { Edge = new(region.ToLocal(c.Edge.A),region.ToLocal(c.Edge.B)), Landing = c.To.Region.ToLocal(c.Landing) }).ToArray();
            }
        }
        HashSet<FaceIsland> dockingIslands = new();
        if (shape.Character)
        {
            foreach (var _ in TraceDockingIslands(shape,dockingIslands)) { }
        }
        var map = BuildOriginsForProfile(shape,dockingIslands.Contains);
        var frontier = new Queue<FaceIsland>(map.Known.Where(p => p.Value).Select(p => p.Key));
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
        foreach (var region in regions)
        {
            // Walking, climbing and swimming profiles share geometry. Retain its
            // union here; Reachable and DebugAI consult the requested profile's map.
            bool previouslyClassified = region.ReachabilityVersion >= 0;
            region.Filter(island => previouslyClassified && island.Reachable || map.Known.GetValueOrDefault(island));
            region.ReachabilityVersion = map.Revision;
        }
        map.Complete = true;
        bakedReach[shape] = map;
    }

    internal IEnumerable<FaceIsland> TraceDockingIslands(AgentShape shape, HashSet<FaceIsland> reached)
    {
        float width = shape.Right - shape.Left;
        var frontier = new Queue<FaceIsland>();
        foreach (var port in DockingPort.List)
        {
            if (DockingEntrance(port) is not (Hull room, Gap gap) || !DockingOpening(gap,width,shape)) { continue; }
            var region = Geometry(RegionKey.Room(room),shape);
            if (!region.RequiresDockingAccess) { continue; }
            var face = region.PassagesFor(shape).TryGetValue(gap,out var anchor)
                ? anchor.Face
                : region.Project(GapEntry(gap,room),Math.Max(48,shape.Top + 20),(f,_) => f.Allows(shape),raw:true).Face;
            if (face != null && face.Allows(shape) && reached.Add(face.Island)) { frontier.Enqueue(face.Island); }
        }
        while (frontier.TryDequeue(out var island))
        {
            foreach (var face in island.Faces)
            {
                var frame = face.Region.Key.Frame;
                var center = face.Region.ToWorld(face.Center);
                var exits = preparing && face.ExitsFor(shape) is { } baked ? baked :
                    ComputeCrossings(face,shape,width,center,center,false,structuralDoors:true);
                foreach (var exit in exits)
                {
                    if (exit.To.Region.Key.Hull?.Submarine != frame || !exit.To.Allows(shape) ||
                        exit.Gap is Gap gap && !DockingOpening(gap,width,shape) || !reached.Add(exit.To.Island)) { continue; }
                    frontier.Enqueue(exit.To.Island);
                }
            }
            yield return island;
        }
    }
}

[HarmonyPatch(typeof(GameSession),nameof(GameSession.StartRound),typeof(LevelData),typeof(bool))]
internal static class RoundNavigation
{
    static void Postfix() => NavigationWorld.Instance.PrepareRound();
}
