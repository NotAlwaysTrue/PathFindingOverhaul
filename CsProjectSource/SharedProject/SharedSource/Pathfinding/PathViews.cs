using System.Runtime.CompilerServices;
using System.Reflection;
using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal static class PathViews
{
    private sealed class SurfacePoint : WayPoint
    {
        private SurfacePoint() : base(Rectangle.Empty,null) { }
        internal MovingSurface Surface = null!;
        internal Vector2 Local;
        public override Vector2 Position => Surface.ToWorld(Local);
    }

    internal static RegionKey RegionOf(WayPoint point) => point is SurfacePoint moving ? new(null,0,0,Surface:moving.Surface) :
        point.CurrentHull is Hull hull ? RegionKey.Room(hull) :
        point.Submarine is Submarine sub && !ExteriorObstacles.IsFixedScene(sub) ? RegionKey.Shell(sub) : RegionKey.Ocean(point.WorldPosition);

    // WayPoint's normal constructors register a network entity, insert it in two global lists
    // and (in the editor) may record an undo operation. A route view has none of those lifetimes.
    internal static WayPoint Location(Vector2 world, Submarine? sub, Hull? hull,MovingSurface? surface = null)
    {
        var wp = (WayPoint)RuntimeHelpers.GetUninitializedObject(surface == null ? typeof(WayPoint) : typeof(SurfacePoint));
        if (wp is SurfacePoint moving) { moving.Surface = surface!; moving.Local = surface!.ToLocal(world); }
        wp.Submarine = sub;
        wp.ShouldBeSaved = false;
        Vector2 pos = world - (sub?.Position ?? Vector2.Zero);
        wp.rect = new Rectangle((int)Math.Round(pos.X) - 2, (int)Math.Round(pos.Y) + 2, 4, 4);
        wp.CurrentHull = hull;
        wp.idCardTags = [];
        wp.tags = [];
        Unsafe.AsRef(in wp.linkedTo) = [];
        Unsafe.AsRef(in wp.BlockingItems) = [];
        Unsafe.AsRef(in wp.ObstructedConnections) = [];
        Unsafe.AsRef(in wp.Prefab) = CoreEntityPrefab.WayPointPrefab;
        return wp;
    }

    internal static WayPoint Create(Region region, Vector2 world, Gap? gap = null)
    {
        Hull? hull = region.Key.Hull;
        var wp = Location(world,region.Key.Frame,hull,region.Key.Surface);
        wp.ConnectedGap = gap;
        wp.Ladders = region.LadderAt(world - region.Offset);
        wp.Stairs = region.StairsAt(world - region.Offset);
        if (Level.Loaded is Level level)
        {
            wp.Ruin = level.Ruins?.Find(r => r.Submarine == wp.Submarine && wp.Submarine != null);
            if (hull == null)
            {
                wp.Cave = level.Caves?.Find(c => c.Area.Contains(world));
                wp.Tunnel = region.TunnelAt(level, world, wp.Cave);
            }
        }
        return wp;
    }
}

internal readonly record struct RoutePoint(Region Region, Vector2 World, Gap? Gap = null);

internal sealed class QueryPolicy(PathFinder finder, Submarine? frame, float width, float outside,
    Func<PathNode, bool>? start, Func<PathNode, bool>? end, Func<PathNode, bool>? filter, bool crouching = false)
{
    private Dictionary<RoutePoint, PathNode>? views;
    private static readonly MethodInfo HelmPenalty = AccessTools.DeclaredMethod(typeof(Steering), "GetNodePenalty");
    private static readonly MethodInfo CharacterPenalty = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), "GetNodePenalty");
    private static readonly MethodInfo CharacterNodePenalty = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), "GetSingleNodePenalty");
    private static readonly MethodInfo BlockTest = AccessTools.DeclaredMethod(typeof(PathNode), nameof(PathNode.IsBlocked));
    private static readonly MethodInfo Traversable = AccessTools.PropertyGetter(typeof(WayPoint), nameof(WayPoint.IsTraversable));
    private static readonly MethodInfo DoorAccess = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), nameof(IndoorsSteeringManager.CanAccessDoor));
    private static readonly MethodInfo StartSide = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), nameof(IndoorsSteeringManager.IsStartNodeOnCharactersSide));
    private readonly bool vanillaHelm = UsesNativePenalty(finder.GetNodePenalty, HelmPenalty);
    private readonly bool vanillaCharacter = UsesNativePenalty(finder.GetNodePenalty, CharacterPenalty);
    private readonly MovementRates? movement = GetMovementRates(finder, crouching);
    private EnvironmentEvaluator? evaluator;
    internal EnvironmentEvaluator? Environment => evaluator ?? (movement.HasValue && NativeActor?.AIController is HumanAIController human
        ? evaluator = new(human) : null);
    internal bool EstimatesTravelTime => movement.HasValue;
    internal bool DistanceOnly => vanillaHelm && filter == null && finder.GetSingleNodePenalty == null;
    internal bool HasCallbacks => filter != null || finder.GetNodePenalty != null || finder.GetSingleNodePenalty != null;
    private bool CanWalkDirectlyUp => vanillaCharacter &&
        finder.GetNodePenalty?.Target is IndoorsSteeringManager { character.AnimController: HumanoidAnimController { CanWalk: true } };
    internal float GapWidth => width;
    internal string? BlockedReason { get; private set; }

    private static bool UsesNativePenalty(Delegate? callback, MethodInfo method) =>
        callback?.Method == method && callback.GetInvocationList().Length == 1 &&
        Harmony.GetPatchInfo(method)?.Owners.Any() != true;

    private readonly record struct MovementRates(float Walk, float Climb, float Descend, float Swim, float Fastest);

    private static MovementRates? GetMovementRates(PathFinder finder, bool crouching)
    {
        if (finder.GetNodePenalty?.Target is not IndoorsSteeringManager
            { character: { AnimController: HumanoidAnimController { CanWalk: true } anim } actor } ||
            finder.GetNodePenalty.Method != CharacterPenalty) { return null; }
        var climbing = actor.Params.ForceSlowClimbing ? anim.WalkParams : anim.RunParams;
        float walk = Math.Max(0.1f, crouching ? anim.HumanCrouchParams.MovementSpeed : anim.RunParams.MovementSpeed);
        float climb = Math.Max(0.1f,climbing.ClimbSpeed);
        float descend = actor.Params.ForceSlowClimbing ? climb : Math.Max(climb,climbing.SlideSpeed);
        float swim = Math.Max(0.1f,(anim.SwimFastParams ?? anim.SwimSlowParams).MovementSpeed);
        return new MovementRates(walk,climb,descend,swim,Math.Max(descend,Math.Max(walk,swim)));
    }

    internal float MinimumTravelCost(Vector2 a, Vector2 b) =>
        ConvertUnits.ToSimUnits(Vector2.Distance(a,b)) / (movement?.Fastest ?? 1);

    private PathNode View(RoutePoint key)
    {
        views ??= new();
        if (views.TryGetValue(key, out var node)) { return node; }
        var view = PathViews.Create(key.Region, key.World, key.Gap);
        views[key] = node = new(view) { TempPosition = ConvertUnits.ToSimUnits(key.World - (frame?.Position ?? Vector2.Zero)) };
        return node;
    }

    internal bool Endpoint(Face f, Vector2 p, bool first)
    {
        var point = new RoutePoint(f.Region, p);
        var endpointFilter = first ? start : end;
        return FitsPosture(f,p) && (endpointFilter == null || endpointFilter(View(point))) &&
            (f.Region.Key.Hull?.Submarine != null && PlainInterior || Allowed(point));
    }

    internal bool FitsPosture(Face face, Vector2 point) => !crouching || face.Mode != NavAction.Crouch ||
        !BelowWater(face.Region,point);

    internal static bool BelowWater(Region region, Vector2 point) =>
        region.Key.Hull is Hull { WaterVolume: > 0 } hull && point.Y < hull.WorldSurface;

    // Several vanilla tasks check candidate routes before creating a GoTo.
    // Relax their indoor-only predicates on exterior nodes, keeping checks
    // on rooms, task-specific end filters and third-party callbacks intact.
    private bool? exteriorTaskNodes;

    private static bool IsCrewRouteFilter(Func<PathNode, bool> predicate)
    {
        if (predicate.GetInvocationList().Length != 1) { return false; }
        var owner = predicate.Method.DeclaringType;
        if (owner?.IsDefined(typeof(CompilerGeneratedAttribute), false) == true) { owner = owner.DeclaringType; }
        return owner == typeof(AIObjectiveGetItem) || owner == typeof(HumanAIController) ||
            owner == typeof(AIObjectiveFindSafety) || owner == typeof(AIObjectiveCombat) || owner == typeof(AIObjectiveIdle);
    }

    private bool PassesFilter(RoutePoint point) =>
        filter == null || filter(View(point)) ||
        point.Region.Key.Hull == null && (exteriorTaskNodes ??= IsCrewRouteFilter(filter));

    private bool Allowed(RoutePoint n) => PassesFilter(n) &&
        (finder.GetSingleNodePenalty == null || finder.GetSingleNodePenalty(View(n)).HasValue);

    private Character? NativeActor => vanillaCharacter ? (finder.GetNodePenalty?.Target as IndoorsSteeringManager)?.character : null;

    private bool? nativeNodes, plainInterior, nativeDoors;
    private Dictionary<(Gap Gap, int Side), float?>? doorCosts;
    private bool NativeNodes => nativeNodes ??= UsesNativePenalty(finder.GetSingleNodePenalty, CharacterNodePenalty) &&
        finder.GetSingleNodePenalty?.Target == finder.GetNodePenalty?.Target;
    private bool CanUseShortcut => NativeActor != null && filter == null && NativeNodes;

    internal bool CanApproachBlockedDoors => NativeActor?.AIController is HumanAIController && NativeNodes;

    // A fresh waypoint in a submarine cannot be blocked by a cave. The native
    // edge callback can additionally veto a climb. Use the full checks for
    // tall ascents, frame transitions, filters and patched predicates.
    // AIObjectiveGoTo's side check runs in Endpoint, never on interior edges.
    internal bool PlainInterior => plainInterior ??= end == null && CanUseShortcut && Environment != null &&
        (start == null || start.Target == finder.GetNodePenalty?.Target && UsesNativePenalty(start, StartSide)) &&
        Harmony.GetPatchInfo(BlockTest)?.Owners.Any() != true &&
        Harmony.GetPatchInfo(Traversable)?.Owners.Any() != true;

    private float? SinglePenalty(RoutePoint point, Vector2? approach)
    {
        if (finder.GetSingleNodePenalty == null) { return 0; }
        // The native button predicate only tests which side of the door the
        // approach is on. Share its wiring traversal within this search only.
        if (point.Gap is not { ConnectedDoor: { } door } gap || !approach.HasValue ||
            point.Region.Key.Hull?.Submarine == null || !PlainInterior ||
            !(nativeDoors ??= Harmony.GetPatchInfo(DoorAccess)?.Owners.Any() != true))
        { return finder.GetSingleNodePenalty(View(point)); }
        var offset = approach.Value - door.Item.WorldPosition;
        var key = (gap, Math.Sign(door.IsHorizontal ? offset.Y : offset.X));
        doorCosts ??= new();
        if (!doorCosts.TryGetValue(key, out var penalty))
        { doorCosts[key] = penalty = finder.GetSingleNodePenalty(View(point)); }
        return penalty;
    }

    internal NavAction? EnvironmentAction(RoutePoint from, RoutePoint to)
    {
        if (NativeActor is not { } actor || Math.Abs(to.World.Y - from.World.Y) <= 0.01f ||
            from.Region.Key.Hull == null || to.Region.Key.Hull == null) { return null; }
        var a = from.Region.ToLocal(from.World);
        var b = to.Region.ToLocal(to.World);
        if (actor.CanClimb && from.Region.LadderAt(a) is Ladder ladder &&
            ladder == to.Region.LadderAt(b) && ladder.Item.IsInteractable(actor)) { return NavAction.Climb; }
        if (actor.AnimController.CanWalk && from.Region.StairsAt(a) is Structure stairs &&
            stairs == to.Region.StairsAt(b) && !stairs.IsDisabled) { return NavAction.Stairs; }
        return null;
    }

    internal IEnumerable<Portal> EnvironmentLines(Region region)
    {
        if (region.Key.Hull == null || NativeActor is not { } actor) { yield break; }
        if (Environment is { } env) { foreach (var line in env.Lines(region.Key.Hull)) { yield return line; } }
        if (actor.CanClimb)
        {
            foreach (var ladder in region.Ladders)
            {
                if (ladder.Item.IsHidden || !ladder.Item.IsInteractable(actor)) { continue; }
                var bounds = ladder.Item.WorldRect;
                float x = ladder.Item.WorldPosition.X;
                yield return new(new(x, bounds.Y - bounds.Height), new(x, bounds.Y));
            }
        }
        if (actor.AnimController.CanWalk)
        {
            foreach (var (stairs, line) in region.StairRuns)
            {
                if (!stairs.IsDisabled) { yield return new(region.ToWorld(line.A), region.ToWorld(line.B)); }
            }
        }
    }

    internal float DirectCrouchCost(RoutePoint from, RoutePoint to)
    {
        // Reuse the standing endpoints only for native walking queries. The
        // environment review must see hazards encountered in either posture.
        var delta = to.World - from.World;
        if (!PlainInterior || Math.Abs(delta.Y) > Math.Abs(delta.X) || EnvironmentAction(from,to).HasValue)
        { return float.PositiveInfinity; }
        var low = new QueryPolicy(finder,frame,width,outside,start,end,filter,crouching:true) { evaluator = Environment };
        float cost = low.DirectCost(from,to);
        // A penalized segment may have a safer crouching detour. Leave that
        // choice to the full posture search instead of accepting the shortcut.
        return cost <= ConvertUnits.ToSimUnits(delta.Length()) / low.movement!.Value.Walk
            ? cost : float.PositiveInfinity;
    }

    internal float DirectCost(RoutePoint from, RoutePoint to)
    {
        if (!CanUseShortcut || NativeActor is not { AnimController.CanWalk: true } actor ||
            from.Region != to.Region || from.Region.Key.Hull == null || from.Gap != null || to.Gap != null)
        { return float.PositiveInfinity; }
        var action = EnvironmentAction(from,to);
        var delta = to.World - from.World;
        if (!action.HasValue && delta.Y > Math.Abs(delta.X))
        { return CanWalkDirectlyUp && Region.IsDirectAscent(from,to) ? Step(from,to) : float.PositiveInfinity; }
        if (!action.HasValue && -delta.Y > Math.Abs(delta.X) && ConvertUnits.ToSimUnits(-delta.Y) > actor.AnimController.ImpactTolerance / 2)
        { return float.PositiveInfinity; }
        var region = from.Region;
        bool dryCrouch = crouching && !BelowWater(region,from.World) && !BelowWater(region,to.World);
        return region.CoversWalkingSegment(from.World,to.World,useLadder: action == NavAction.Climb,useCrouch: dryCrouch)
            ? Step(from,to) : float.PositiveInfinity;
    }

    internal float Step(RoutePoint a, RoutePoint b, RoutePoint? passageApproach = null, bool ignoreDoorAccess = false)
    {
        if (crouching && (a.Region.Key.Hull == null || b.Region.Key.Hull == null))
        { return float.PositiveInfinity; }
        float exposure = ConvertUnits.ToSimUnits(Vector2.Distance(a.World,b.World));
        if (DistanceOnly) { return exposure; }
        // Allow for one display unit of rounding at each waypoint.
        var origin = a.Region.Key.Hull;
        bool nativeStep = origin?.Submarine != null && origin.Submarine == b.Region.Key.Hull?.Submarine &&
            b.World.Y - a.World.Y < WayPoint.LadderWaypointInterval * 0.8f - 2 && PlainInterior;
        if (nativeStep && a.Region == b.Region && b.Gap == null)
        {
            if (exposure == 0) { return 0; }
            var cost = new RouteCost();
            var rates = movement!.Value;
            bool climb = EnvironmentAction(a,b) == NavAction.Climb;
            IntegrateRoom(origin!,a.World,b.World,exposure,rates,climb,ref cost);
            return cost.Total;
        }
        Vector2? approach = null;
        if (b.Gap?.ConnectedDoor is Door door)
        {
            RoutePoint source = passageApproach ?? a;
            Vector2 offset = source.World - door.Item.WorldPosition;
            if (Math.Abs(door.IsHorizontal ? offset.Y : offset.X) < 2)
            {
                approach = source.Region.Key.Hull?.WorldPosition ?? 2 * door.Item.WorldPosition - b.World;
            }
            else { approach = source.World; }
        }
        using var doorApproach = new DoorApproachPenalty.Scope(approach);
        // A missing wall section can have a fluid opening below 0.9 even though the collider is gone.
        // Keep the real gap for caller filters and route invalidation.
        bool openWall = b.Gap is { ConnectedWall: not null } opening && NavigationWorld.OpenBreach(opening);
        var destination = openWall || ignoreDoorAccess && b.Gap?.ConnectedDoor is { CanBeTraversed: false }
            ? b with { Gap = null } : b;
        float? singleCost = nativeStep && destination.Gap == null ? 0f : SinglePenalty(destination,approach);
        if (singleCost == null || !PassesFilter(b))
        {
            BlockedReason = b.Gap?.ConnectedDoor is Door blockedDoor ? $"Door {blockedDoor.Item.ID} rejected by access or node filter" : "Node filter or single-node callback rejected passage";
            return float.PositiveInfinity;
        }
        // A cached door check needs neither a source nor a destination PathNode.
        // Use the same ladder and door data that PathViews.Create would copy.
        if (nativeStep && float.IsFinite(singleCost.Value))
        {
            var cost = new RouteCost();
            var rates = movement!.Value;
            bool climb = EnvironmentAction(a,b) == NavAction.Climb;
            IntegratePassage(origin, b.Region.Key.Hull, a.World,b.World,exposure,rates,climb,ref cost);
            AddDoorTime(a.Gap?.ConnectedDoor,destination.Gap?.ConnectedDoor,ref cost);
            return cost.Total + Math.Max(0,singleCost.Value) / rates.Fastest;
        }
        var destinationView = HasCallbacks ? View(destination) : null;
        var sourceView = !vanillaHelm && finder.GetNodePenalty != null ? View(a) : null;
        float? penalty = sourceView != null && !nativeStep ? finder.GetNodePenalty!(sourceView,destinationView!) : singleCost;
        if (!penalty.HasValue && CanWalkDirectlyUp && Region.IsDirectAscent(a,b))
        {
            penalty = DirectAscentPenalty(a,b);
        }
        if (!penalty.HasValue || !float.IsFinite(penalty.Value))
        { BlockedReason = "Movement or edge callback rejected passage"; return float.PositiveInfinity; }
        // The vanilla edge callback has already enforced the movement veto. Its
        // water/fire charges and vertical travel are replaced by the integral.
        if (Environment != null && a.Region.Key.Hull != null) { penalty = singleCost; }
        var result = new RouteCost();
        Accumulate(sourceView?.Waypoint, destinationView?.Waypoint, a.Region.Key.Hull, b.Region.Key.Hull,
            a.World,b.World,exposure,ref result);
        return result.Total + Math.Max(0, penalty.Value) / (movement?.Fastest ?? 1);
    }

    private void IntegrateRoom(Hull room, Vector2 a, Vector2 b, float distance, MovementRates rates,
        bool climb, ref RouteCost result)
    {
        float dry = climb ? b.Y < a.Y ? rates.Descend : rates.Climb : rates.Walk;
        Environment!.Integrate(room,a,b,distance,dry,climb ? dry : rates.Swim,ref result);
    }

    private void IntegratePassage(Hull? origin, Hull? endRoom, Vector2 a, Vector2 b, float distance,
        MovementRates rates, bool climb, ref RouteCost result)
    {
        if (distance == 0) { return; }
        if (origin == endRoom) { IntegrateRoom(origin!,a,b,distance,rates,climb,ref result); return; }
        // Portal nodes straddle the two clearance planes.
        float dry = climb ? b.Y < a.Y ? rates.Descend : rates.Climb : rates.Walk;
        float wet = climb ? dry : rates.Swim;
        Vector2 mid = (a+b)*0.5f;
        if (origin != null) { Environment!.Integrate(origin,a,mid,distance/2,dry,wet,ref result); }
        else { result.Travel += distance/(2*wet); }
        if (endRoom != null) { Environment!.Integrate(endRoom,mid,b,distance/2,dry,wet,ref result); }
        else { result.Travel += distance/(2*wet); }
    }

    private static void AddDoorTime(Door? from, Door? to, ref RouteCost result)
    {
        if (to is { IsBroken: false, IsFullyOpen: false } gate && from != gate)
        { result.Interaction += (1-gate.OpenState)/Math.Max(0.1f,gate.OpeningSpeed); }
    }

    private void Accumulate(WayPoint? from, WayPoint? to, Hull? origin, Hull? endRoom,
        Vector2 a, Vector2 b, float distance, ref RouteCost result)
    {
        if (movement is { } rates)
        {
            bool climb = Math.Abs(b.Y-a.Y)>0.01f && from?.Ladders is { } ladder && ladder == to?.Ladders &&
                NativeActor is { CanClimb: true } actor && ladder.Item.IsInteractable(actor);
            if (Environment != null && (origin != null || endRoom != null))
            {
                IntegratePassage(origin,endRoom,a,b,distance,rates,climb,ref result);
            }
            else
            {
                float dry = climb ? b.Y < a.Y ? rates.Descend : rates.Climb : rates.Walk;
                result.Travel += distance/(from?.IsInWater == true && to?.IsInWater == true ? rates.Swim : dry);
            }
            AddDoorTime(from?.ConnectedDoor,to?.ConnectedDoor,ref result);
        }
        else { result.Travel += distance; }
        if (origin == null)
        { result.Interaction += (Math.Max(0,outside)+(finder.ApplyPenaltyToOutsideNodes ? 100 : 0))/(movement?.Fastest ?? 1); }
    }

    internal RouteCost Remaining(Character actor, SteeringPath path)
    {
        var result = new RouteCost();
        Vector2 at = actor.WorldPosition;
        WayPoint? previous = null;
        for (int i = Math.Max(0,path.CurrentIndex); i < path.Nodes.Count; i++)
        {
            var node = path.Nodes[i];
            Accumulate(previous,node,previous == null ? actor.CurrentHull : previous.CurrentHull,node.CurrentHull,at,
                node.WorldPosition,ConvertUnits.ToSimUnits(Vector2.Distance(at,node.WorldPosition)),ref result);
            previous = node;
            at = node.WorldPosition;
        }
        return result;
    }

    private float? DirectAscentPenalty(RoutePoint from, RoutePoint to)
    {
        var previous = from;
        float penalty = 0;
        int segments = (int)Math.Ceiling((to.World.Y - from.World.Y) / 32);
        for (int i = 1; i <= segments; i++)
        {
            Vector2 point = Vector2.Lerp(from.World, to.World, (float)i / segments);
            var next = i == segments ? to : new RoutePoint(from.Region, point);
            if (i < segments && !Allowed(next)) { return null; }
            // Retain native checks at each step of a continuous ascent.
            if (finder.GetNodePenalty(View(previous), View(next)) is not float cost || !float.IsFinite(cost)) { return null; }
            penalty = Math.Max(penalty, cost);
            previous = next;
        }
        return penalty;
    }
}
