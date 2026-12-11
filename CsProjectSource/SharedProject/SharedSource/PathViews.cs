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
    private readonly Dictionary<RoutePoint, PathNode> views = new();
    private static readonly MethodInfo HelmPenalty = AccessTools.DeclaredMethod(typeof(Steering), "GetNodePenalty");
    private static readonly MethodInfo CharacterPenalty = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), "GetNodePenalty");
    private static readonly MethodInfo CharacterNodePenalty = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), "GetSingleNodePenalty");
    private readonly bool vanillaHelm = UsesNativePenalty(finder.GetNodePenalty, HelmPenalty);
    private readonly bool vanillaCharacter = UsesNativePenalty(finder.GetNodePenalty, CharacterPenalty);
    private readonly MovementRates? movement = GetMovementRates(finder, crouching);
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
        if (views.TryGetValue(key, out var node)) { return node; }
        var view = PathViews.Create(key.Region, key.World, key.Gap);
        views[key] = node = new(view) { TempPosition = ConvertUnits.ToSimUnits(key.World - (frame?.Position ?? Vector2.Zero)) };
        return node;
    }

    internal bool Endpoint(Face f, Vector2 p, bool first)
    {
        var point = new RoutePoint(f.Region, p);
        var endpointFilter = first ? start : end;
        return FitsPosture(f,p) && (endpointFilter == null || endpointFilter(View(point))) && Allowed(point);
    }

    internal bool FitsPosture(Face face, Vector2 point) => !crouching || face.Mode != NavAction.Crouch ||
        !BelowWater(face.Region,point);

    internal static bool BelowWater(Region region, Vector2 point) =>
        region.Key.Hull is Hull { WaterVolume: > 0 } hull && point.Y < hull.WorldSurface;

    private bool Allowed(RoutePoint n) => (filter == null || filter(View(n))) &&
        (finder.GetSingleNodePenalty == null || finder.GetSingleNodePenalty(View(n)).HasValue);

    private Character? NativeActor => vanillaCharacter ? (finder.GetNodePenalty?.Target as IndoorsSteeringManager)?.character : null;

    private bool CanUseShortcut => NativeActor != null && filter == null &&
        UsesNativePenalty(finder.GetSingleNodePenalty, CharacterNodePenalty) &&
        finder.GetSingleNodePenalty?.Target == finder.GetNodePenalty?.Target;

    internal bool CanApproachBlockedDoors => NativeActor?.AIController is HumanAIController &&
        UsesNativePenalty(finder.GetSingleNodePenalty, CharacterNodePenalty) &&
        finder.GetSingleNodePenalty?.Target == finder.GetNodePenalty?.Target;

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
        var single = finder.GetSingleNodePenalty;
        // A missing wall section can have a fluid opening below 0.9 even though the collider is gone.
        // Keep the real gap for caller filters and route invalidation.
        bool openWall = b.Gap is { ConnectedWall: not null } opening && NavigationWorld.OpenBreach(opening);
        var destination = openWall || ignoreDoorAccess && b.Gap?.ConnectedDoor is { CanBeTraversed: false }
            ? b with { Gap = null } : b;
        var destinationView = HasCallbacks ? View(destination) : null;
        float? singleCost = single == null ? 0f : single(destinationView!);
        if (singleCost == null || filter != null && !filter(View(b)))
        {
            BlockedReason = b.Gap?.ConnectedDoor is Door blockedDoor ? $"Door {blockedDoor.Item.ID} rejected by access or node filter" : "Node filter or single-node callback rejected passage";
            return float.PositiveInfinity;
        }
        var sourceView = !vanillaHelm && finder.GetNodePenalty != null ? View(a) : null;
        float? penalty = sourceView != null ? finder.GetNodePenalty!(sourceView,destinationView!) : singleCost;
        if (!penalty.HasValue && CanWalkDirectlyUp && Region.IsDirectAscent(a,b))
        {
            penalty = DirectAscentPenalty(a,b);
        }
        if (!penalty.HasValue || !float.IsFinite(penalty.Value))
        { BlockedReason = "Movement or edge callback rejected passage"; return float.PositiveInfinity; }
        // The native callback also charges for vertical motion in otherwise safe rooms.
        // Keep its movement veto and hazard costs while estimating the cost of motion separately.
        if (vanillaCharacter && a.Region.Key.Hull is Hull origin && origin.FireCount == 0 &&
            (finder.GetNodePenalty?.Target is IndoorsSteeringManager { character.NeedsAir: false } ||
                origin.WaterVolume <= 100f * origin.Rect.Width && origin.WaterVolume <= origin.Volume))
        {
            penalty = singleCost;
        }
        float penaltyRate = movement?.Fastest ?? 1;
        if (movement is { } rates && exposure > 0 && sourceView != null && destinationView != null)
        {
            var ladder = sourceView.Waypoint.Ladders;
            bool climb = Math.Abs(b.World.Y - a.World.Y) > 0.01f && ladder != null && ladder == destinationView.Waypoint.Ladders &&
                NativeActor is { CanClimb: true } actor && ladder.Item.IsInteractable(actor);
            float speed = climb
                ? b.World.Y < a.World.Y ? rates.Descend : rates.Climb
                : sourceView.Waypoint.IsInWater && destinationView.Waypoint.IsInWater ? rates.Swim : rates.Walk;
            exposure /= speed;
        }
        float cost = exposure + Math.Max(0, penalty.Value) / penaltyRate;
        if (movement.HasValue && b.Gap?.ConnectedDoor is { IsBroken: false, IsFullyOpen: false } gate &&
            a.Gap?.ConnectedDoor != gate)
        {
            cost += (1 - gate.OpenState) / Math.Max(0.1f,gate.OpeningSpeed);
        }
        if (finder.GetSingleNodePenalty?.Target is IndoorsSteeringManager steering &&
            steering.character?.AIController is HumanAIController human && b.Region.Key.Hull is Hull room)
        {
            if (human.UnsafeHulls.Contains(room)) { cost += exposure * 4; }
            if (room.FireCount > 0) { cost += exposure * room.FireCount; }
        }
        if (a.Region.Key.Hull == null)
        { cost += (Math.Max(0, outside) + (finder.ApplyPenaltyToOutsideNodes ? 100 : 0)) / penaltyRate; }
        return cost;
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
            // The walking mesh supports the whole segment. Keep the native checks for each step.
            if (finder.GetNodePenalty(View(previous), View(next)) is not float cost || !float.IsFinite(cost)) { return null; }
            penalty = Math.Max(penalty, cost);
            previous = next;
        }
        return penalty;
    }
}
