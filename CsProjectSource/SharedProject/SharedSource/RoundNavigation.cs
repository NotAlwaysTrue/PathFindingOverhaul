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
    internal readonly record struct TileBounds(int Left,int Bottom,int Right,int Top);
    internal TileBounds? SeaBounds { get; private set; }
    private AgentShape? crewShape;
    internal AgentShape CrewShape => crewShape ??= LoadCrewShape();

    private static AgentShape LoadCrewShape()
    {
        var human = CharacterPrefab.HumanPrefab;
        var ragdoll = human == null ? null : RagdollParams.GetDefaultRagdollParams<HumanRagdollParams>(
            human.Identifier,human.ConfigElement.Element,human.ContentPackage);
        return ragdoll?.Colliders.FirstOrDefault() is { } collider
            ? AgentShape.ForCollider(collider) with { Species = human!.Identifier }
            : AgentShape.Swimmer(32,64);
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
                candidate.Species != requested.Species && !candidate.Species.IsEmpty ||
                candidate.Left > requested.Left || candidate.Right < requested.Right ||
                candidate.Bottom > requested.Bottom || candidate.Top < requested.Top) { continue; }
            long area = (long)(candidate.Right-candidate.Left+1)*(candidate.Top-candidate.Bottom+1);
            if (candidate.Walk != requested.Walk || candidate.Climb != requested.Climb) { area += 1L << 40; }
            if (area < best) { best = area; match = candidate; }
        }
        return profileMatches[requested] = match;
    }

    internal void PrepareRound()
    {
        if (Level.Loaded is not Level loaded) { return; }
        if (frozen && level == loaded) { return; }
        int size = RegionKey.TileSize;
        PrepareMeshes(loaded,null,new(-1,(int)Math.Ceiling(loaded.BottomPos/(double)size)-1,loaded.Size.X/size,loaded.Size.Y/size));
    }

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
        // A submarine test has open water but no generated level boundary.
        var lo = RegionKey.Ocean(low);
        var hi = RegionKey.Ocean(high);
        PrepareMeshes(null,main,new(lo.X-2,lo.Y-2,hi.X+2,hi.Y+2));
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
            if (port.Door?.LinkedGap is not Gap gap || gap.linkedTo.OfType<Hull>().FirstOrDefault(h =>
                h.Submarine == port.Item.Submarine && h.ShouldBeSaved) is not Hull room) { continue; }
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
                profiles.Add(Profile(AgentShape.ForCharacter(ai)));
                profiles.Add(Profile(AgentShape.ForCharacter(ai,ai.MinGapSize)));
            }
        }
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
        foreach (var shape in profiles.Where(p => p.Character).ToArray())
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
                foreach (var gap in hull.ConnectedGaps)
                {
                    if (gap.Removed || HiddenPassage(gap) || room.Passages.ContainsKey(gap)) { continue; }
                    var portal = GapEntry(gap,hull);
                    var projected = room.Project(portal,Math.Max(48,shape.Top+20),raw:true);
                    if (projected.Face == null) { continue; }
                    var anchor = new PassageAnchor(projected.Face,projected.Point-room.Offset,portal-room.Offset);
                    room.Passages.Add(gap,anchor);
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
        var map = Reachability(shape);
        foreach (var region in regions)
        {
            foreach (var face in region.RawFaces)
            {
                if (face.StaticExits != null) { continue; }
                face.StaticExits = ComputeCrossings(face,shape,shape.Right-shape.Left,map.Origin,map.Origin,false)
                    .Where(c => (c.To.Region.Key.Hull == null) == (region.Key.Hull == null) &&
                        c.To.Region.Key.Frame == region.Key.Frame && c.To.Region.Key.Surface == region.Key.Surface)
                    .Select(c => c with { Edge = new(region.ToLocal(c.Edge.A),region.ToLocal(c.Edge.B)), Landing = c.To.Region.ToLocal(c.Landing) }).ToArray();
            }
        }
        var frontier = new Queue<FaceIsland>(map.Known.Where(p => p.Value).Select(p => p.Key));
        while (frontier.TryDequeue(out var island))
        {
            foreach (var face in island.Faces)
            {
                foreach (var exit in Crossings(face,shape,shape.Right - shape.Left,map.Origin,map.Origin))
                {
                    if (exit.To.Allows(shape) && exit.To.Island != island && map.Known.TryAdd(exit.To.Island,true))
                    { frontier.Enqueue(exit.To.Island); }
                }
            }
        }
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
}

[HarmonyPatch(typeof(GameSession),nameof(GameSession.StartRound),typeof(LevelData),typeof(bool))]
internal static class RoundNavigation
{
    static void Postfix() => NavigationWorld.Instance.PrepareRound();
}
