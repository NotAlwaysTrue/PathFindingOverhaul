using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Barotrauma;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    // The temporary path owns the frontier. Replacing a task/path drops the only
    // key, so abandoned requests cannot keep actors or round geometry alive.
    private static readonly ConditionalWeakTable<SteeringPath,SuspendedSearch> suspended = new();

    private readonly record struct SteeringRequest(PathFinder Finder, AgentShape Shape, Submarine? Host,
        Vector2 Goal, float Width, float Outside, bool Visibility, Delegate? StartFilter, Delegate? EndFilter,
        Delegate? NodeFilter, Delegate? EdgePenalty, Delegate? NodePenalty, bool PenalizeOutside,
        ISpatialEntity? GoalEntity = null);

    private sealed class SuspendedSearch(SteeringRequest request, (Face Face, Vector2 Point) source,
        (Face Face, Vector2 Point) target, Vector2 start, SearchBuffers buffers, int nearest,
        bool approachDoors, SearchBudget budget, HashSet<RegionKey>? corridor, bool sawHazard)
    {
        internal readonly long Tick = SimulationTime.Ticks;
        internal readonly SearchBuffers Buffers = buffers;
        internal readonly int Nearest = nearest;
        internal readonly bool ApproachDoors = approachDoors;
        internal readonly HashSet<RegionKey>? Corridor = corridor;
        internal readonly bool SawHazard = sawHazard;
        internal WallSearch? Wall;
        internal bool RetryStandingDoors;
        internal bool Crouching => request.Shape.Crouches;
        internal (Face Face, Vector2 Point) Source = source, Target = target;
        private readonly int revision = NavigationWorld.Instance.QueryRevision;
        private readonly long breaches = NavigationWorld.Instance.BreachRevision;
        private readonly long permissions = NavigationWorld.Instance.DoorRevision(request.Shape.Actor);
        private readonly Vector2 offset = source.Face.Region.Offset;
        private readonly Vector2 position = start;
        private readonly DropAllowance allowed = budget.AllowedDrops, deferred = budget.DeferredDrops;

        internal bool Restore(SteeringRequest next, Vector2 from, QueryPolicy policy)
        {
            var world = NavigationWorld.Instance;
            if (Tick >= SimulationTime.Ticks || next != request || revision != world.QueryRevision ||
                breaches != world.BreachRevision || permissions != world.DoorRevision(next.Shape.Actor)) { return false; }
            var delta = Source.Face.Region.Offset - offset;
            if (!Buffers.Current(delta) || !Source.Face.Allows(next.Shape) || !Target.Face.Allows(next.Shape)) { return false; }
            if (Wall != null)
            {
                if (!Wall.Restore(from,delta,next.Shape,policy,next.Visibility)) { return false; }
            }
            else if (Vector2.DistanceSquared(from,position + delta) > 150 * 150 ||
                !ValidStoredDestination(Target.Face,Target.Point + delta,next.Shape,policy,
                    ConvertUnits.ToDisplayUnits(next.Goal) + (next.Host?.Position ?? Vector2.Zero),next.Visibility))
            { return false; }
            Source.Point += delta;
            Target.Point += delta;
            if (delta != Vector2.Zero) { Buffers.Translate(delta); }
            policy.Budget.AllowedDrops = allowed;
            policy.Budget.DeferredDrops = deferred;
            Buffers.Suspended = false;
            Buffers.Trail.Clear();
            Buffers.FunnelEdges.Clear();
            Buffers.Corners.Clear();
            Buffers.RouteRegions.Clear();
            Buffers.RouteGaps.Clear();
            return true;
        }
    }

    private static SuspendedSearch? TakeSearch(SteeringPath path, SteeringRequest request, Vector2 start, QueryPolicy policy)
    {
        if (!suspended.TryGetValue(path,out var search)) { return null; }
        suspended.Remove(path);
        return search.Restore(request,start,policy) ? search : null;
    }

    // A live seek can advance once per simulation tick. The normal path refresh
    // timer and cost hysteresis must not delay or reject a longer, complete path.
    internal static bool ContinueSearch(IndoorsSteeringManager manager, SteeringPath previous, Vector2 goal,
        float width, Func<PathNode,bool>? start, Func<PathNode,bool>? end, Func<PathNode,bool>? filter,
        bool visible, float outside)
    {
        if (!suspended.TryGetValue(previous,out var search)) { return false; }
        manager.findPathTimer = Math.Max(0,manager.findPathTimer);
        if (search.Tick == SimulationTime.Ticks || !FrameBudget.CanSeek(manager,previous)) { return true; }
        FrameBudget.Serving(manager);
        var actor = manager.character;
        var finder = manager.PathFinder;
        finder.InsideSubmarine = actor.Submarine != null && !actor.Submarine.Info.IsRuin;
        finder.ApplyPenaltyToOutsideNodes = actor.Submarine != null && !actor.IsProtectedFromPressure;
        var path = Find(finder,actor.SimPosition,goal,actor.Submarine,width,start,end,filter,outside,
            actor.CurrentHull,visible,"Continue search",currentStairs:actor.AnimController.Stairs,
            currentPath:previous,allowSegments:true);
        // Preserve only the common, already traversed prefix. Different branches
        // can have the same length but require different doors or ladders.
        int skip = 0;
        while (skip < previous.CurrentIndex && skip + 1 < path.Nodes.Count)
        {
            var a = previous.Nodes[skip];
            var b = path.Nodes[skip];
            if (a.CurrentHull != b.CurrentHull || a.ConnectedGap != b.ConnectedGap || a.Ladders != b.Ladders ||
                Vector2.DistanceSquared(a.WorldPosition,b.WorldPosition) > 4) { break; }
            skip++;
        }
        if (skip > 0) { path.SkipToNode(skip); }
        manager.SetPath(goal,path);
        manager.findPathTimer = 1;
        return true;
    }

    private sealed partial class SearchBuffers
    {
        private readonly Dictionary<Region,(Vector2 Offset,int Water,float Rotation,bool[] Switches)> offsets = new();
        private readonly Dictionary<Gap,int> gates = new();
        private int capturedExits;

        private static int Water(Region room) => room.Key.Hull is { WaterVolume: > 0 } hull
            ? (int)MathF.Floor((hull.Surface - hull.Rect.Y) / 12) : int.MinValue;

        internal void Snapshot(Region target)
        {
            // All reached regions except the source are destinations of exits.
            // Inspect only newly built exits on subsequent slices.
            void Track(Region room)
            {
                if (!offsets.ContainsKey(room)) { offsets.Add(room,(room.Offset,Water(room),room.Key.Surface?.Body.Rotation ?? 0,room.CaptureSwitches())); }
            }
            Track(Visits[0].Face.Region);
            Track(target);
            foreach (ref readonly var exit in CollectionsMarshal.AsSpan(Exits)[capturedExits..])
            {
                Track(exit.To.Region);
                if (exit.Gap is Gap gap && !gates.ContainsKey(gap)) { gates.Add(gap,RouteRecord.DoorState(gap)); }
                if (exit.ArrivalGap is Gap arrival && !gates.ContainsKey(arrival)) { gates.Add(arrival,RouteRecord.DoorState(arrival)); }
            }
            capturedExits = Exits.Count;
        }

        internal bool Current(Vector2 delta)
        {
            foreach (var (room,old) in offsets)
            {
                if (!room.MatchSwitches(old.Switches) || Water(room) != old.Water ||
                    !Region.SamePose(old.Offset,room.Offset,delta,old.Rotation,room.Rotation,room.Active)) { return false; }
            }
            foreach (var (gap,state) in gates)
            {
                if (gap.Removed || RouteRecord.DoorState(gap) != state) { return false; }
            }
            return true;
        }

        // Search geometry uses world coordinates. Uniform motion (e.g. walking
        // in a moving submarine) preserves all costs, priorities and face IDs.
        internal void Translate(Vector2 delta)
        {
            foreach (var (room,old) in offsets) { offsets[room] = (room.Offset,old.Water,old.Rotation,old.Switches); }
            foreach (ref var v in CollectionsMarshal.AsSpan(Visits))
            { v = v with { Node = v.Node with { World = v.Node.World + delta } }; }
            Labels.Clear();
            var root = Visits[0];
            Labels[(root.Face,root.Node.World,root.Node.Gap)] = 0;
            for (int i = 0; i < Exits.Count; i++)
            {
                var c = Exits[i];
                c = c with { Landing = c.Landing + delta, Entry = c.Entry + delta, Edge = c.Edge.Offset(delta) };
                Exits[i] = c;
                Labels[(c.To,c.Landing,c.ArrivalGap ?? c.Gap)] = Bounds[i].Label;
            }
            foreach (var (face,range) in Ranges)
            {
                var box = range.Clear;
                Ranges[face] = range with { Clear = new(box.Min + delta,box.Max + delta) };
            }
            foreach (ref var sample in CollectionsMarshal.AsSpan(Samples)) { sample = sample.Offset(delta); }
            foreach (var (room,guide) in Preferred)
            { Preferred[room] = (guide.Exit + delta,guide.Tail,guide.Index); }
        }
    }
}
