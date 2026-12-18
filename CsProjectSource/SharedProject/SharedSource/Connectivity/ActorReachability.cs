using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class NavigationWorld
{
    private bool HasNoEntrance(Region room, AgentShape shape) =>
        !room.HeightVariant && room.IncomingFaces == null && IsBakedInterior(room) &&
        GetBreachIndex(shape)?.Regions.ContainsKey(room.Key) != true;

    // The structural map only proves a negative in one direction: from
    // a known island into a disconnected room. An actor starting inside
    // the excluded component can still move throughout that component.
    internal bool IsolatedDestination(Face source, Face target, AgentShape shape)
    {
        var room = target.Region;
        if (!frozen || room == source.Region || room.Key.Hull == null ||
            source.Region.Key.Hull != shape.Actor?.CurrentHull) { return false; }
        if (!Disconnected(source,room,shape)) { return false; }
        // Check the other posture's structural connectivity without
        // running a second path search. Low beams may connect the rooms.
        return shape.Crouches || shape.Actor!.AnimController.InWater || shape.Crouching() is not AgentShape low ||
            Disconnected(source,Geometry(room.Key,low),low);
    }

    private bool Disconnected(Face source, Region room, AgentShape shape)
    {
        if (HasNoEntrance(room,shape)) { return true; }
        if (room.HeightVariant && !room.PassagesPrepared) { GetPassageAnchors(room); }
        if (!room.RequiresDockingAccess || !source.Region.RequiresDockingAccess ||
            source.Region.Key.Frame != room.Key.Frame || !IsBakedInterior(room)) { return false; }
        var map = Reachability(shape);
        var linked = ReconnectedVesselRooms(shape);
        bool Known(FaceIsland island) => map.Known.GetValueOrDefault(island) || linked?.Contains(island) == true;
        foreach (var island in room.Islands)
        {
            if (Known(island)) { return false; }
        }
        if (!shape.Crouches) { return Known(source.Island); }
        // Lazily generated height layers have different island identities.
        var start = Geometry(source.Region.Key,shape);
        return start.Project(shape.Actor!.WorldPosition,140).Face is Face low && Known(low.Island);
    }

    // Standalone candidate queries (e.g. repair positions) have no path
    // yet. Expand only as far as needed, sharing the frontier across the
    // candidates of one actor at one position during this simulation tick.
    private readonly HashSet<FaceIsland> actorIslands = [];
    private readonly Queue<FaceIsland> actorFrontier = new();
    private (AgentShape Shape, Hull? Hull, Vector2 Position, double Tick, long Breaches)? actorOrigin;

    private void ClearActorReachability()
    {
        actorOrigin = null;
        actorIslands.Clear();
        actorFrontier.Clear();
    }

    private Face? ActorStart(RegionKey key, Vector2 position, AgentShape shape)
    {
        var region = Geometry(key,shape);
        return region.ProjectFor(shape,position,Math.Max(140,shape.High.Y-shape.Low.Y),
            (_,point) => Navigator.Visible(position,point,region) &&
                !ExteriorObstacles.SegmentBlocked(key,point,point,shape)).Face;
    }

    private bool ReachableFromActor(Face target, AgentShape shape)
    {
        var actor = shape.Actor!;
        if (actor.Removed) { return false; }
        var position = actor.WorldPosition;
        var hull = actor.CurrentHull is Hull current ? RoomAt(current,position) : null;
        if (hull != target.Region.Key.Hull && HasNoEntrance(target.Region,shape)) { return false; }
        float width = shape.Right - shape.Left;
        var origin = (shape,hull,position,Timing.TotalTime,BreachRevision);
        if (actorOrigin != origin)
        {
            ClearActorReachability();
            if (hull != null && IsDockingPassage(hull))
            {
                foreach (var exit in DockingExits(hull,shape,width))
                {
                    if (Usable(exit.Hatch,width,shape)) { Visit(exit.Anchor.Face); }
                }
            }
            else
            {
                var key = hull != null ? RegionKey.Room(hull) : OpenWaterKey(position,shape,actor.Submarine);
                if (ActorStart(key,position,shape) is Face first) { Visit(first); }
            }
            actorOrigin = origin;
        }
        if (actorIslands.Contains(target.Island)) { return true; }
        // A breach adds transitions on both sides. Only the rooms in the
        // live index need dynamic crossings while checking repair positions.
        var breaches = GetBreachIndex(shape);
        // Follow outgoing edges: a one-way drop is not a way back up.
        while (actorFrontier.TryDequeue(out var island))
        {
            var room = island.Faces[0].Region;
            bool baked = IsBakedInterior(room) && breaches?.Regions.ContainsKey(room.Key) != true;
            foreach (var face in island.Faces)
            {
                if (face.Region.Obsolete || !face.Allows(shape)) { continue; }
                if (baked && face.StaticExits is { } exits)
                {
                    // Most triangle edges stay on the same island. Skip them
                    // before constructing any dynamic crossing iterators.
                    if (room.Drops.TryGetValue(face,out var drops))
                    {
                        foreach (var drop in drops)
                        {
                            if (TryPlatformExit(room,shape,drop,out var landing)) { Visit(landing.To); }
                        }
                    }
                    foreach (var edge in exits)
                    {
                        if (actorIslands.Contains(edge.To.Island) ||
                            !ResolveExit(face,edge,shape,width,false,out var exit)) { continue; }
                        if (!exit.IsPassageSpan || CanEnterSpan(face,exit,shape)) { Visit(exit.To); }
                    }
                }
                else
                {
                    foreach (var edge in Crossings(face,shape,width,position,position)) { Visit(edge.To); }
                }
                if (face.Region.Key.Hull is { WaterVolume: > 0 } && swimAnchors.TryGetValue(face,out var anchors))
                {
                    foreach (var (to,span) in anchors)
                    {
                        if (CanSwimAcross(face.Region,span,shape)) { Visit(to); }
                    }
                }
            }
            if (actorIslands.Contains(target.Island)) { return true; }
        }
        return false;

        void Visit(Face face)
        {
            if (!face.Region.Obsolete && face.Allows(shape) && actorIslands.Add(face.Island))
            { actorFrontier.Enqueue(face.Island); }
        }
    }

    private readonly List<Portal> actorParts = [];
    private bool CanEnterSpan(Face face, Crossing exit, AgentShape shape)
    {
        if (!PassageParts(face,exit,shape,actorParts,out var delta)) { return false; }
        foreach (var part in actorParts)
        {
            if (PassagePoint(face,exit,shape,part,delta,out _)) { return true; }
        }
        return false;
    }
}
