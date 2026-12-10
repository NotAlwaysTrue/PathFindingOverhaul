using System.Diagnostics;
using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal enum NavAction : byte { Walk, Swim, Steer, Climb, Stairs, Drop, Door, BreakDoor, Breach, Dock }
internal readonly record struct RouteStep(WayPoint Target, NavAction Action, Entity? Interaction);

internal sealed class RouteRecord(AgentShape shape, Region[] regions, Gap[] gaps, string reason)
{
    internal string Reason { get; } = reason;
    internal AgentShape Shape => shape;
    internal RouteStep[] Steps { get; private set; } = [];
    internal void SetActions(SteeringPath path, IndoorsSteeringManager? owner)
    {
        Steps = new RouteStep[path.Nodes.Count];
        for (int i = 0; i < Steps.Length; i++)
        {
            var n = path.Nodes[i];
            Steps[i] = n switch
            {
                { ConnectedDoor: Door d } => new(n, owner?.ShouldBreakDoor(d) == true && !d.IsOpen ? NavAction.BreakDoor : NavAction.Door, d.Item),
                { ConnectedGap: Gap g } => new(n, !g.ShouldBeSaved ? NavAction.Dock : NavAction.Breach, g),
                { Ladders: Ladder l } => new(n, NavAction.Climb, l.Item),
                { Stairs: Structure stairs } => new(n, NavAction.Stairs, stairs),
                _ when shape.Vessel != null => new(n, NavAction.Steer, null),
                _ when n.IsInWater => new(n, NavAction.Swim, null),
                _ when i > 0 && path.Nodes[i - 1].WorldPosition.Y - n.WorldPosition.Y > 48 => new(n, NavAction.Drop, null),
                _ => new(n, NavAction.Walk, null)
            };
        }
    }
    private readonly Dictionary<RegionKey, Region> byKey = regions.ToDictionary(r => r.Key);
    private readonly Dictionary<Gap, (int State, Vector2 Location)> gates = gaps.ToDictionary(g => g, g => (DoorState(g), g.WorldPosition));
    private int cursor;
    private int lastHelmIndex = -1;
    private float lastHelmDistance;
    internal bool HelmIsAdvancing(SteeringPath path, Submarine sub)
    {
        if (path.CurrentNode is not WayPoint current) { return false; }
        float distance = Vector2.Distance(sub.WorldPosition,current.WorldPosition);
        bool moved = lastHelmIndex != path.CurrentIndex || lastHelmDistance - distance > 100;
        lastHelmIndex = path.CurrentIndex;
        lastHelmDistance = distance;
        return moved && NavigationWorld.Instance.SegmentFits(sub.WorldPosition,current.WorldPosition,shape);
    }
    private static int DoorState(Gap g) => HashCode.Combine(g.ConnectedDoor?.IsStuck, g.ConnectedDoor?.IsJammed,
        g.ConnectedDoor?.Impassable, g.ConnectedDoor?.IsBroken, g.linkedTo.Count, g.ConnectedDoor == null && g.Open <= 0.05f);
    private bool Current(Region r) => !r.Obsolete && r.Key.Hull?.Removed != true && r.Key.Surface?.Active != false &&
        ReferenceEquals(r, NavigationWorld.Instance.Geometry(r.Key, shape));
    internal bool Valid(SteeringPath path)
    {
        using var timing = new SimulationTime.Section();
        if (shape.Vessel is Submarine sub)
        {
            var b = sub.GetDockedBorders();
            if (b.Left != shape.Left || b.Right != shape.Right || b.Y != shape.Top || b.Y - b.Height != shape.Bottom) { return false; }
        }
        if (path.CurrentNode is WayPoint at && at.CurrentHull == null)
        {
            var pos = shape.Actor?.WorldPosition ?? shape.Vessel?.WorldPosition;
            if (pos.HasValue && ExteriorObstacles.SegmentBlocked(PathViews.RegionOf(at),pos.Value,at.WorldPosition,shape)) { return false; }
        }
        for (int i = path.CurrentIndex; i < Math.Min(path.CurrentIndex + 2, path.Nodes.Count); i++)
        {
            var n = path.Nodes[i];
            if (n.ConnectedGap is Gap g && gates.TryGetValue(g,out var gate) &&
                (!NavigationWorld.Usable(g,0,shape) || DoorState(g) != gate.State ||
                !g.IsRoomToRoom && Vector2.DistanceSquared(g.WorldPosition,gate.Location) > 32*32)) { return false; }
            var key = PathViews.RegionOf(n);
            if (byKey.TryGetValue(key, out var r))
            {
                if (!Current(r)) { return false; }
                if (i == path.CurrentIndex && r.Project(n.WorldPosition, 2, raw: true).Face is Face current &&
                    !NavigationWorld.Instance.Reachable(current, shape)) { return false; }
            }
        }
        cursor = (cursor + 1) % regions.Length;
        return Current(regions[cursor]);
    }
}

internal static class Navigator
{
    internal static readonly ConditionalWeakTable<SteeringPath, RouteRecord> Routes = new();
    internal static readonly ConditionalWeakTable<SteeringPath, string> Failures = new();
    private sealed class RequestHistory { internal Vector2? Goal; internal string? Invalidation; }
    private static readonly ConditionalWeakTable<PathFinder, RequestHistory> history = new();
    internal static void Invalidated(PathFinder finder) => history.GetOrCreateValue(finder).Invalidation = "Passage or geometry changed";
    internal static long Queries, Failed;
    private static readonly double[] durations = new double[512];
    private static int nextSample;
    internal static double P95 => durations.Where(v => v > 0).Order().Skip(Math.Max(0, (int)Math.Ceiling(Math.Min(Queries, durations.Length) * 0.95) - 1)).FirstOrDefault();
    internal static void Reset() { Routes.Clear(); Failures.Clear(); history.Clear(); Queries = Failed = nextSample = 0; Array.Clear(durations); }

    internal static SteeringPath Find(PathFinder finder, Vector2 start, Vector2 end, Submarine? host, float gapWidth,
        Func<PathNode, bool>? startFilter, Func<PathNode, bool>? endFilter, Func<PathNode, bool>? nodeFilter,
        float outsidePenalty, Hull? startHull, bool visibility, string reason, AgentShape? overrideShape = null,
        Structure? currentStairs = null, SteeringPath? currentPath = null)
    {
        using var timing = new SimulationTime.Section();
        long time = Stopwatch.GetTimestamp();
        var offset = host?.Position ?? Vector2.Zero;
        var a = ConvertUnits.ToDisplayUnits(start) + offset;
        var b = ConvertUnits.ToDisplayUnits(end) + offset;
        var shape = overrideShape ?? Shape(finder, gapWidth, host ?? startHull?.Submarine, a, b);
        var policy = new QueryPolicy(finder, host, Math.Max(gapWidth, shape.Character ? shape.Right - shape.Left : 0),
            outsidePenalty, startFilter, endFilter, nodeFilter);
        var previous = history.GetOrCreateValue(finder);
        string cause = previous.Invalidation ?? (previous.Goal is not Vector2 old ? "New route" :
            Vector2.DistanceSquared(old, b) > 16 ? "Target moved" : "Route refresh");
        previous.Goal = b; previous.Invalidation = null;
        string description = $"{cause} ({reason})";
        SteeringPath path;
        if (endFilter != null && shape.Actor?.AIController is HumanAIController human &&
            human.ObjectiveManager.GetFirstActiveObjective<AIObjectiveGoTo>() is { Target: Gap leak } approach &&
            leak.ConnectedWall != null && Vector2.DistanceSquared(leak.WorldPosition, b) < 4)
        {
            // A breach is centered in the wall. Its position can be outside every Hull.
            // Approach it from a linked room without requiring a passage through the breach.
            SteeringPath? repairPath = null;
            Vector2 workPosition = b - (shape.Actor.AnimController.AimSourceWorldPos - shape.Actor.WorldPosition);
            foreach (Hull room in leak.linkedTo.OfType<Hull>().OrderByDescending(h => h == shape.Actor.CurrentHull))
            {
                var candidate = Search(a, workPosition, shape, startHull, policy, visibility, description, currentStairs,
                    currentPath, false, room, approach.CloseEnough);
                if (!candidate.Unreachable) { repairPath = candidate; break; }
            }
            path = repairPath ?? NoPath("No reachable welding position in a room adjoining the leak");
        }
        else
        {
            path = Search(a, b, shape, startHull, policy, visibility, description, currentStairs, currentPath,
                directSwim: overrideShape?.Actor?.AIController is EnemyAIController && !policy.HasCallbacks);
        }
        if (Routes.TryGetValue(path, out var record)) { record.SetActions(path, finder.GetNodePenalty?.Target as IndoorsSteeringManager); }
        Queries++;
        if (path.Unreachable) { Failed++; }
        durations[nextSample] = Stopwatch.GetElapsedTime(time).TotalMilliseconds;
        nextSample = (nextSample + 1) % durations.Length;
        return path;
    }

    private static AgentShape Shape(PathFinder finder, float width, Submarine? host, Vector2 start, Vector2 end)
    {
        if (finder.GetNodePenalty?.Target is Steering steering && steering.controlledSub is Submarine sub)
        {
            var r = sub.GetDockedBorders();
            // GetDockedBorders is relative to the controlled vessel's origin.
            return new(r.X, r.Y - r.Height, r.Right, r.Y, false, sub);
        }
        if (finder.GetSingleNodePenalty?.Target is IndoorsSteeringManager manager && manager.character?.AIController is AIController ai)
        { return AgentShape.ForCharacter(ai, width); }
        if (!finder.isCharacter) { return new(0,0,0,0,false,null); }
        var world = NavigationWorld.Instance;
        var crew = world.CrewShape;
        if (host != null || Hull.FindHull(start)?.Submarine != null || Hull.FindHull(end)?.Submarine != null ||
            world.OpenWaterKey(start,crew).Exterior != null || world.OpenWaterKey(end,crew).Exterior != null)
        {
            if (width <= crew.Right - crew.Left) { return crew; }
            int halfWidth = (int)Math.Ceiling(width / 2);
            return crew with { Left = -halfWidth, Right = halfWidth };
        }
        return AgentShape.Swimmer(width,width);
    }

    private static (Face? Face, Vector2 Point) Endpoint(Vector2 p, AgentShape shape, Hull? hint, QueryPolicy policy, bool first, bool visibility,
        Structure? stairs = null, SteeringPath? current = null, Submarine? preferred = null,
        Hull? workRoom = null, float reach = float.PositiveInfinity)
    {
        var h = workRoom ?? (shape.Character ? Hull.FindHull(p, hint) : null);
        var world = NavigationWorld.Instance;
        if (workRoom == null && h != null && preferred != null && h.Submarine != preferred && preferred.entityGrid?.GetEntities(p-preferred.Position) is { } nearby)
        {
            foreach (var entity in nearby)
            {
                if (entity is Hull own && !own.Removed && Submarine.RectContains(own.WorldRect,p)) { h=own; break; }
            }
        }
        if (h != null) { return Project(RegionKey.Room(h)); }
        RegionKey? tried = null;
        if (preferred != null)
        {
            var local = world.OpenWaterKey(p,shape,preferred);
            if (local.IsShell)
            {
                tried = local;
                if (Project(local) is { Face: not null } projected) { return projected; }
            }
        }
        var water = world.OpenWaterKey(p,shape);
        if (water == tried) { return Project(RegionKey.Ocean(p)); }
        var bestWater = Project(water);
        return preferred != null && water.IsShell && bestWater.Face == null ? Project(RegionKey.Ocean(p)) : bestWater;

        (Face? Face,Vector2 Point) Project(RegionKey key)
        {
            var region = world.Geometry(key, shape);
            if (h == null && ExteriorObstacles.SegmentBlocked(key,p,p,shape)) { return (null,default); }
            // An item on a wall or a character lying down projects onto the nearest walkable band.
            // Never snap across a wall into an unrelated room or cave.
            float Preference(Vector2 q)
            {
                // Prefer retaining the current stair or nearby route when two projections
                // are comparable. Never move the start to a later door or another room.
                float penalty = stairs != null && region.StairsAt(q - region.Offset) != stairs ? 24 * 24 : 0;
                if (current?.CurrentNode is WayPoint n && n.CurrentHull == h)
                { penalty += Math.Min(16 * 16, Vector2.DistanceSquared(q, n.WorldPosition) * 0.01f); }
                return penalty;
            }
            float range = h == null ? Math.Max(140, (shape.High - shape.Low).Length()) : Math.Max(180, h.Rect.Height);
            bool Allowed(Face face,Vector2 point) => face.Allows(shape) && !ExteriorObstacles.SegmentBlocked(key,point,point,shape) &&
                policy.Endpoint(face, point, first) && (!visibility || Visible(p, point, region));
            // Points inside an excluded island must never snap through its wall.
            var occupied = region.Project(p,0.04f,raw:true).Face;
            if (workRoom == null && occupied != null && !world.Reachable(occupied,shape)) { return (null,default); }
            range = Math.Min(range, reach);
            var best = region.Project(p,range,Allowed,stairs != null || current != null ? Preference : null,raw:true);
            if (best.Face == null || world.Reachable(best.Face,shape)) { return best; }
            return region.Project(p,range,(face,point) => Allowed(face,point) && world.Reachable(face,shape),
                stairs != null || current != null ? Preference : null,raw:true);
        }
    }

    private static bool Visible(Vector2 a, Vector2 b, Region r)
    {
        if (Vector2.DistanceSquared(a, b) < 16) { return true; }
        var offset = r.Key.Hull?.Submarine?.Position ?? Vector2.Zero;
        var start = ConvertUnits.ToSimUnits(a - offset);
        var end = ConvertUnits.ToSimUnits(b - offset);
        return Submarine.PickBody(start, end, collisionCategory: r.Key.Hull == null ? Physics.CollisionLevel : Physics.CollisionWall,
            customPredicate: f => r.Key.Hull == null || f.Body.UserData is Structure { IsPlatform: false, StairDirection: Direction.None }) == null;
    }

    private sealed record Visit(Face Face, RoutePoint Node, float G, Visit? Parent, Crossing Via);

    private static SteeringPath NoPath(string reason)
    {
        var result = new SteeringPath(true);
        Failures.Add(result, reason);
        return result;
    }

    private static SteeringPath Search(Vector2 start, Vector2 end, AgentShape shape, Hull? startHull, QueryPolicy policy, bool visibility, string reason,
        Structure? currentStairs, SteeringPath? currentPath, bool directSwim, Hull? workRoom = null,
        float reach = float.PositiveInfinity)
    {
        var home = shape.Actor?.CurrentHull?.Submarine ?? shape.Actor?.Submarine;
        var source = Endpoint(start, shape, startHull ?? shape.Actor?.CurrentHull, policy, true, visibility, currentStairs, currentPath,home);
        var target = Endpoint(end, shape, null, policy, false, visibility, preferred:home, workRoom:workRoom, reach:reach);
        if (source.Face == null) { return NoPath("No visible traversable start for this agent or start filter"); }
        if (target.Face == null) { return NoPath("No visible traversable destination for this agent or end filter"); }
        RoutePoint src = new(source.Face.Region, source.Point), dst = new(target.Face.Region, target.Point);
        if ((directSwim || policy.DistanceOnly) && src.Region.Key.IsOcean && dst.Region.Key.IsOcean)
        {
            var tiles = new List<Region> { src.Region };
            if (NavigationWorld.Instance.SegmentFits(src.World,dst.World,shape,tiles))
            {
                var direct = new SteeringPath { Cost = policy.Step(src,dst) };
                Add(direct,src.Region,src.World);
                Add(direct,dst.Region,dst.World);
                Routes.Add(direct,new(shape,tiles.Append(dst.Region).Distinct().ToArray(),[],reason));
                return direct;
            }
        }
        var root = new Visit(source.Face, src, 0, null, default);
        Visit? finish = null;
        float finalCost = float.PositiveInfinity;
        var targetFrame = dst.Region.Key.Frame;
        bool preferVessel = home != null && src.Region.Key.Frame == home && targetFrame != null && (targetFrame == home || home.IsConnectedTo(targetFrame));
        var corridor = preferVessel ? null : NavigationWorld.Instance.Corridor(src.Region.Key,dst.Region.Key,shape,policy.GapWidth,start,end);
        if (!preferVessel && corridor == null) { return NoPath("Disconnected rooms or sea tiles"); }
        var open = new PriorityQueue<Visit, float>();
        var alternatives = new PriorityQueue<Visit, float>();
        var best = new Dictionary<(Face, RoutePoint), float> { [(root.Face, src)] = 0 };
        var crossings = new Dictionary<Face, Crossing[]>();
        open.Enqueue(root, ConvertUnits.ToSimUnits(Vector2.Distance(source.Point, target.Point)));
        Explore(open, true);
        // Resume at the exits from the proposed corridor. Settled states inside
        // it only need expanding again if an alternate entrance lowers their cost.
        if (!preferVessel || finish == null) { Explore(alternatives, false); }
        void Explore(PriorityQueue<Visit,float> queue, bool preferCorridor)
        {
            while (queue.TryDequeue(out var v, out float priority))
            {
                if (priority >= finalCost) { break; }
                if (v.G != best[(v.Face, v.Node)]) { continue; }
                if (v.Face == target.Face)
                {
                    float cost = ExteriorObstacles.SegmentBlocked(v.Face.Region.Key,v.Node.World,dst.World,shape)
                        ? float.PositiveInfinity : v.G + policy.Step(v.Node, dst);
                    if (cost < finalCost) { finish = v; finalCost = cost; }
                    if (v.G >= finalCost) { continue; }
                }
                if (!crossings.TryGetValue(v.Face, out var exits))
                { crossings[v.Face] = exits = NavigationWorld.Instance.Crossings(v.Face, shape, policy.GapWidth, start, end).ToArray(); }
                foreach (var c in exits)
                {
                    if (!c.To.Allows(shape)) { continue; }
                    RoutePoint via = new(v.Face.Region, c.Via, c.Gap);
                    RoutePoint landing = new(c.To.Region, c.Landing, c.ArrivalGap ?? c.Gap);
                    var state = (c.To, landing);
                    float remaining = ConvertUnits.ToSimUnits(Vector2.Distance(c.Landing, target.Point));
                    float lowerBound = v.G + ConvertUnits.ToSimUnits(Vector2.Distance(v.Node.World,via.World))
                        + ConvertUnits.ToSimUnits(Vector2.Distance(via.World,landing.World));
                    if (lowerBound + remaining >= finalCost ||
                        best.TryGetValue(state,out float previous) && previous <= lowerBound) { continue; }
                    if (ExteriorObstacles.SegmentBlocked(v.Face.Region.Key,v.Node.World,via.World,shape,
                        c.Gap != null ? c.To.Region.Key.Hull?.Submarine : null)) { continue; }
                    float step = policy.Step(v.Node, via);
                    if (!float.IsFinite(step)) { continue; }
                    // Evaluate the transition itself even for a zero-length room-to-room portal.
                    float crossing = via == landing ? 0 : policy.Step(via, landing, v.Node);
                    float score = v.G + step + crossing;
                    if (!float.IsFinite(score) || best.TryGetValue(state, out previous) && previous <= score) { continue; }
                    best[state] = score;
                    var next = new Visit(c.To, landing, score, v, c);
                    var frame = c.To.Region.Key.Frame;
                    bool preferred = !preferCorridor || (preferVessel
                        ? frame == home || targetFrame != home && frame != null && home!.IsConnectedTo(frame)
                        : corridor!.Contains(c.To.Region.Key));
                    var frontier = preferred ? queue : alternatives;
                    frontier.Enqueue(next, score + remaining);
                }
            }
        }
        if (finish == null) { return NoPath(policy.BlockedReason ?? "No connected triangle corridor with sufficient clearance"); }
        var visits = new List<Visit>();
        for (Visit? v = finish; v.Parent != null; v = v.Parent) { visits.Add(v); }
        visits.Reverse();
        // The vanilla public Cost accumulates F along the parent chain. Consumers use
        // its scale for path-switch hysteresis; geometric length is a separate property.
        var result = new SteeringPath { Cost = finalCost + visits.Sum(v => v.G + ConvertUnits.ToSimUnits(Vector2.Distance(v.Via.Landing, target.Point))) };
        Add(result, source.Face.Region, source.Point);
        Vector2 anchor = source.Point;
        Region region = source.Face.Region;
        var edges = new List<Portal>();
        void Flush(Vector2 p)
        {
            foreach (var corner in MeshMath.Funnel(anchor, edges, p)) { AddSegment(result, region, corner); }
            anchor = p; edges.Clear();
        }
        foreach (var v in visits)
        {
            var edge = v.Via.Edge;
            if (v.Via.Gap == null && !v.Via.Action && v.Face.Mode == v.Parent!.Face.Mode && (v.Face.Region == region ||
                v.Face.Region.Key.IsOcean && region.Key.IsOcean))
            {
                // Face vertices are CCW. Viewed from the old face, its outgoing edge runs right to left.
                Vector2 direction = v.Face.Region.ToWorld(v.Face.Center) - v.Parent!.Face.Region.ToWorld(v.Parent.Face.Center);
                if (shape.Vessel != null)
                {
                    // A path along the exact edge of the vessel envelope makes the
                    // native helm brake against the wall. Leave steering room on
                    // long portals while retaining a passage through narrow ones.
                    float length = Vector2.Distance(edge.A,edge.B);
                    float inset = Math.Min(0.3f, (shape.Right - shape.Left) * 0.35f / Math.Max(1,length));
                    edge = new(Vector2.Lerp(edge.A,edge.B,inset),Vector2.Lerp(edge.B,edge.A,inset));
                }
                edges.Add(MeshMath.Cross(direction, edge.A - edge.Middle) >= 0 ? edge : new(edge.B, edge.A));
                continue;
            }
            Flush(v.Via.Via);
            if (v.Via.Gap is Gap gap)
            {
                // Keep a single actionable door node; the next node lies on the far side.
                var old = result.Nodes[^1];
                old.ConnectedGap = gap;
                old.Ladders ??= v.Face.Region.LadderAt(v.Via.Landing - v.Face.Region.Offset);
            }
            region = v.Face.Region; anchor = v.Via.Landing;
            Add(result, region, anchor);
            if (v.Via.ArrivalGap!=null) { result.Nodes[^1].ConnectedGap=v.Via.ArrivalGap; }
        }
        Flush(target.Point);
        if (policy.HasCallbacks || NavigationWorld.Instance.Frozen)
        {
            var previous = src;
            foreach (var wp in result.Nodes)
            {
                var key = PathViews.RegionOf(wp);
                var point = new RoutePoint(NavigationWorld.Instance.Geometry(key, shape), wp.WorldPosition, wp.ConnectedGap);
                if (!float.IsFinite(policy.Step(previous, point)) ||
                    previous.Region.Key.Hull == null && point.Region.Key.Hull == null &&
                    ExteriorObstacles.SegmentBlocked(previous.Region.Key.IsShell ? previous.Region.Key :
                        point.Region.Key,previous.World,point.World,shape))
                {
                    // String pulling can produce a direct edge rejected by a legacy callback.
                    // Retain the exact portal transitions accepted during A* in that case.
                    result = new SteeringPath { Cost = result.Cost };
                    Add(result, src.Region, src.World);
                    foreach (var v in visits)
                    {
                        Add(result, v.Parent!.Face.Region, v.Via.Via);
                        if (v.Via.Gap != null) { result.Nodes[^1].ConnectedGap = v.Via.Gap; }
                        Add(result, v.Face.Region, v.Via.Landing);
                        if ((v.Via.ArrivalGap ?? v.Via.Gap) is Gap arrivalGap) { result.Nodes[^1].ConnectedGap = arrivalGap; }
                    }
                    Add(result, dst.Region, dst.World);
                    break;
                }
                previous = point;
            }
        }
        if (shape.Vessel != null && policy.DistanceOnly) { result = ShortenHelmRoute(result,shape); }
        Routes.Add(result, new(shape, visits.Select(v => v.Face.Region).Append(source.Face.Region).Distinct().ToArray(),
            result.Nodes.Select(n=>n.ConnectedGap).OfType<Gap>().Distinct().ToArray(), reason));
        return result;
    }

    private static SteeringPath ShortenHelmRoute(SteeringPath route,AgentShape vessel)
    {
        var nodes = route.Nodes;
        if (nodes.Count < 3) { return route; }
        var result = new SteeringPath { Cost=route.Cost };
        int i = 0;
        while (true)
        {
            var at = nodes[i];
            at.linkedTo.Clear();
            if (result.Nodes.Count > 0)
            {
                var previous=result.Nodes[^1];
                previous.linkedTo.Add(at); at.linkedTo.Add(previous);
            }
            result.AddNode(at);
            if (i == nodes.Count-1) { return result; }
            int next = i+1;
            if (PathViews.RegionOf(at).IsOcean && PathViews.RegionOf(nodes[next]).IsOcean)
            {
                while (next+1 < nodes.Count && PathViews.RegionOf(nodes[next+1]).IsOcean &&
                    NavigationWorld.Instance.SegmentFits(at.WorldPosition,nodes[next+1].WorldPosition,vessel))
                { next++; }
            }
            i = next;
        }
    }

    private static void AddSegment(SteeringPath result, Region region, Vector2 end)
    {
        Vector2 start = result.Nodes[^1].WorldPosition;
        if (region.Key.Hull != null)
        {
            int steps = (int)Math.Ceiling(Vector2.Distance(start, end) / WayPoint.LadderWaypointInterval);
            for (int i = 1; i < steps; i++)
            {
                var p = Vector2.Lerp(start, end, (float)i / steps);
                if (region.LadderAt(p - region.Offset) != null || region.StairsAt(p - region.Offset) != null)
                { Add(result, region, p); }
            }
        }
        Add(result, region, end);
    }

    private static void Add(SteeringPath path, Region region, Vector2 p)
    {
        if (path.Nodes.Count > 0 && PathViews.RegionOf(path.Nodes[^1]) == region.Key && Vector2.DistanceSquared(path.Nodes[^1].WorldPosition,p) < 1) { return; }
        var view = PathViews.Create(region, p);
        if (path.Nodes.Count > 0)
        {
            var prev = path.Nodes[^1];
            prev.linkedTo.Add(view);
            view.linkedTo.Add(prev);
        }
        path.AddNode(view);
    }
}
