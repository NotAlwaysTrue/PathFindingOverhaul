using System.Runtime.CompilerServices;
using System.Reflection;
using System.Reflection.Emit;
using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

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
        if (Level.Loaded is not { } level) { return wp; }
        if (wp.Submarine != null && level.Ruins != null)
        {
            foreach (var ruin in level.Ruins)
            {
                if (ruin.Submarine == wp.Submarine) { wp.Ruin = ruin; break; }
            }
        }
        if (hull == null)
        {
            if (level.Caves != null)
            {
                foreach (var cave in level.Caves)
                {
                    if (cave.Area.Contains(world)) { wp.Cave = cave; break; }
                }
            }
            if (!level.Generating) { wp.Tunnel = TunnelIndex.Find(wp.Cave?.Tunnels ?? level.Tunnels,world); }
        }
        return wp;
    }
}

internal readonly record struct RoutePoint(Region Region, Vector2 World, Gap? Gap = null);

internal enum DropAllowance { None, Ordinary, Forced }

// Charge once when a face's exits are built, not once per incoming label.
// Rebuilding a face for a different posture or a door retry costs another unit.
internal sealed class SearchBudget(bool character, bool localSwimProbe = false)
{
    internal const int InitialFaceLimit = 512;
    private const int CharacterFaceLimit = 2 * InitialFaceLimit;
    internal DropAllowance AllowedDrops { get; set; }
    internal DropAllowance DeferredDrops { get; set; }

    // Retry only the least risky class actually encountered. A forced edge
    // pruned on the first pass will be seen again on the ordinary pass.
    internal bool DeferDrop(PlatformDrop drop)
    {
        var required = drop.Forced ? DropAllowance.Forced : DropAllowance.Ordinary;
        if (required <= AllowedDrops) { return false; }
        if (DeferredDrops == DropAllowance.None || required < DeferredDrops) { DeferredDrops = required; }
        return true;
    }
    // Helm and level-progress queries can span the entire ocean map.
    internal bool ReserveForCrouch { get; set; }
    private int FaceLimit => !character ? 16384 : ReserveForCrouch ? InitialFaceLimit : CharacterFaceLimit;
    private int expanded;
    private int visits = localSwimProbe ? 128 : int.MaxValue;
    internal bool Exhausted => expanded >= FaceLimit || visits == 0;
    internal bool TryVisit()
    {
        if (visits == 0) { return false; }
        visits--;
        return true;
    }
    internal bool TryExpand()
    {
        if (expanded >= FaceLimit) { return false; }
        expanded++;
        return true;
    }
    internal string Failure => visits == 0 ? "Local swim probe reached its search limit" :
        $"Search reached the limit of {FaceLimit} triangle faces";
}

internal sealed class QueryPolicy(PathFinder finder, Submarine? frame, float width, float outside,
    Func<PathNode, bool>? start, Func<PathNode, bool>? end, Func<PathNode, bool>? filter, bool crouching = false,
    SearchBudget? budget = null, bool observe = true)
{
    private Dictionary<RoutePoint, PathNode>? views;
    private static readonly MethodInfo HelmPenalty = AccessTools.DeclaredMethod(typeof(Steering), "GetNodePenalty");
    private static readonly MethodInfo CharacterPenalty = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), "GetNodePenalty");
    private static readonly MethodInfo CharacterNodePenalty = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), "GetSingleNodePenalty");
    private static readonly MethodInfo BlockTest = AccessTools.DeclaredMethod(typeof(PathNode), nameof(PathNode.IsBlocked));
    private static readonly MethodInfo Traversable = AccessTools.PropertyGetter(typeof(WayPoint), nameof(WayPoint.IsTraversable));
    private static readonly MethodInfo DoorAccess = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), nameof(IndoorsSteeringManager.CanAccessDoor));
    private static readonly MethodInfo ConnectedDoor = AccessTools.PropertyGetter(typeof(WayPoint), nameof(WayPoint.ConnectedDoor));
    private static readonly MethodInfo ConnectedGap = AccessTools.PropertyGetter(typeof(WayPoint), nameof(WayPoint.ConnectedGap));
    private static readonly MethodInfo SetGap = AccessTools.PropertySetter(typeof(WayPoint), nameof(WayPoint.ConnectedGap));
    private static readonly MethodInfo StartSide = AccessTools.DeclaredMethod(typeof(IndoorsSteeringManager), nameof(IndoorsSteeringManager.IsStartNodeOnCharactersSide));
    private static readonly MethodInfo Interactable = AccessTools.DeclaredMethod(typeof(Item), nameof(Item.IsInteractable),
        [typeof(Character), typeof(bool)]);
    private readonly bool vanillaHelm = UsesNativePenalty(finder.GetNodePenalty, HelmPenalty);
    private readonly bool vanillaCharacter = UsesNativePenalty(finder.GetNodePenalty, CharacterPenalty);
    private readonly MovementRates? movement = GetMovementRates(finder, crouching);
    private EnvironmentEvaluator? evaluator;
    private Dictionary<Hull, float>? vanillaHazards;
    private bool sawVanillaHazard;
    internal bool SawHazard => sawVanillaHazard || evaluator is { SawHazard: true };
    private bool UsesCrewRates => movement.HasValue && NativeActor?.AIController is HumanAIController;
    internal EnvironmentEvaluator? Environment => evaluator ?? (NavigationSettings.Environment && movement.HasValue && NativeActor?.AIController is HumanAIController human
        ? evaluator = new(human,observe) : null);
    internal bool EstimatesTravelTime => movement.HasValue;
    internal bool DistanceOnly => vanillaHelm && filter == null && finder.GetSingleNodePenalty == null;
    internal bool HasCallbacks => filter != null || finder.GetNodePenalty != null || finder.GetSingleNodePenalty != null;
    private bool CanWalkDirectlyUp => vanillaCharacter &&
        finder.GetNodePenalty?.Target is IndoorsSteeringManager { character.AnimController: HumanoidAnimController { CanWalk: true } };
    internal float GapWidth => width;
    internal SearchBudget Budget { get; } = budget ?? new(finder.isCharacter);
    internal bool AllowSegments { get; set; }
    internal bool IsolatedDestination { get; set; }
    internal bool MissingDestination { get; set; }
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

    // The approach stays within one room. It cannot use the fast ladder
    // descent rate without a descending segment and a ladder in that room.
    internal float ApproachBound(RoutePoint from, Vector2 to)
    {
        float distance = ConvertUnits.ToSimUnits(Vector2.Distance(from.World,to));
        if (movement is not { } rates) { return distance; }
        if (from.Region.Key.Hull == null || !PlainInterior) { return distance / rates.Fastest; }
        float speed = Math.Max(rates.Walk,rates.Swim);
        if (from.Region.Ladders.Count != 0 && Math.Abs(to.Y - from.World.Y) > 0.01f)
        { speed = Math.Max(speed, to.Y < from.World.Y ? rates.Descend : rates.Climb); }
        // Integration may multiply by the reciprocal instead of dividing.
        return speed < rates.Fastest ? distance / speed * 0.999999f : distance / rates.Fastest;
    }

    private PathNode View(RoutePoint key)
    {
        views ??= new();
        if (views.TryGetValue(key, out var node)) { return node; }
        var view = PathViews.Create(key.Region, key.World, key.Gap);
        views[key] = node = new(view) { TempPosition = ConvertUnits.ToSimUnits(key.World - (frame?.Position ?? Vector2.Zero)) };
        return node;
    }

    internal bool Endpoint(Face f, Vector2 p, bool first) =>
        Endpoint(f.Region,p,first);

    internal bool Endpoint(Region region, Vector2 p, bool first)
    {
        var point = new RoutePoint(region, p);
        var endpointFilter = first ? start : end;
        return (endpointFilter == null || endpointFilter(View(point))) &&
            AllowsApproach(region,p);
    }

    internal static bool BelowWater(Region region, Vector2 point) =>
        region.Key.Hull is Hull hull && BelowWater(hull.WaterVolume,hull.WorldSurface,point.Y);
    internal static bool BelowWater(float volume,float surface,float y) => volume > 0 && y < surface;

    // Movement permissions are resolved before the query. A caller's explicit
    // restriction also applies to exterior nodes, including task prechecks.
    private bool PassesFilter(RoutePoint point) => filter == null ||
        (InsideOnly ? point.Region.Key.Hull != null : filter(View(point)));

    // AIObjectiveGoTo often supplies only n => n.Waypoint.CurrentHull != null.
    // Match the entire predicate, not the compiler-generated lambda number.
    // ExtraNodeFilter, multicast delegates and patched methods keep their callbacks.
    private static readonly MethodInfo CurrentHull = AccessTools.PropertyGetter(typeof(WayPoint),nameof(WayPoint.CurrentHull));
    private static MethodInfo? insidePredicate;
    private bool? insideOnly;
    private bool InsideOnly => insideOnly ??= IsInsidePredicate(filter);

    private static bool IsInsidePredicate(Func<PathNode,bool>? predicate)
    {
        if (predicate == null || predicate.Method.DeclaringType?.DeclaringType != typeof(AIObjectiveGoTo) ||
            predicate.GetInvocationList().Length != 1) { return false; }
        var method = predicate.Method;
        if (Harmony.GetPatchInfo(method)?.Owners.Any() == true || Harmony.GetPatchInfo(CurrentHull)?.Owners.Any() == true)
        { return false; }
        if (method == insidePredicate) { return true; }
        var code = PatchProcessor.GetOriginalInstructions(method);
        if (code.Count != 6 || code[0].opcode != OpCodes.Ldarg_1 ||
            !code[1].LoadsField(AccessTools.Field(typeof(PathNode),nameof(PathNode.Waypoint))) ||
            !code[2].Calls(CurrentHull) || code[3].opcode != OpCodes.Ldnull ||
            code[4].opcode != OpCodes.Cgt_Un || code[5].opcode != OpCodes.Ret) { return false; }
        insidePredicate = method;
        return true;
    }

    // As for endpoints, a plain interior needs no temporary waypoint to
    // run the native obstruction predicate. Custom callbacks still get one.
    internal bool AllowsApproach(Region region, Vector2 p) =>
        region.Key.Hull?.Submarine != null && PlainInterior || Allowed(new(region,p));

    private bool Allowed(RoutePoint n) => PassesFilter(n) &&
        (finder.GetSingleNodePenalty == null || finder.GetSingleNodePenalty(View(n)).HasValue);

    private Character? NativeActor => vanillaCharacter ? (finder.GetNodePenalty?.Target as IndoorsSteeringManager)?.character : null;

    private bool? nativeNodes, nativeInterior, nativeDoors;
    private PathNode? doorProbe;
    private Dictionary<(Gap Gap, int Side), float?>? doorCosts;
    internal int ExpectedDoors { get; set; }
    private bool NativeNodes => nativeNodes ??= UsesNativePenalty(finder.GetSingleNodePenalty, CharacterNodePenalty) &&
        finder.GetSingleNodePenalty?.Target == finder.GetNodePenalty?.Target;

    // Direct crouches stay in one hull and
    // satisfy GoTo's inside-only predicate. Keep other filters intact.
    private bool CanUseShortcut(bool allowInsideOnly) => NativeActor != null &&
        (filter == null || allowInsideOnly && InsideOnly) && NativeNodes;

    internal bool CanApproachBlockedDoors => NativeActor?.AIController is HumanAIController && NativeNodes;

    // A filter can remove an entry, but cannot make an already cheaper, identical
    // landing more expensive. Only use this bound after all return labels exist.
    internal bool CanBoundEntries => NativeInterior;

    // A fresh waypoint in a submarine cannot be blocked by a cave. The native
    // edge callback can additionally veto a climb. Use the full checks for
    // tall ascents, frame transitions, filters and patched predicates.
    // An end predicate must see the actual endpoint in each posture.
    internal bool HasEndFilter => end != null;
    internal bool PlainInterior => (filter == null && end == null || InsideOnly) && NativeInterior;
    private bool NativeInterior => nativeInterior ??= NativeActor != null && NativeNodes && UsesCrewRates &&
        (start == null || start.Target == finder.GetNodePenalty?.Target && UsesNativePenalty(start, StartSide)) &&
        Harmony.GetPatchInfo(BlockTest)?.Owners.Any() != true &&
        Harmony.GetPatchInfo(Traversable)?.Owners.Any() != true;

    internal bool NativeDoorAccess => PlainInterior && (nativeDoors ??=
        Harmony.GetPatchInfo(DoorAccess)?.Owners.Any() != true &&
        Harmony.GetPatchInfo(ConnectedDoor)?.Owners.Any() != true &&
        Harmony.GetPatchInfo(ConnectedGap)?.Owners.Any() != true &&
        Harmony.GetPatchInfo(SetGap)?.Owners.Any() != true);

    private float? SinglePenalty(RoutePoint point, Vector2? approach)
    {
        if (finder.GetSingleNodePenalty == null) { return 0; }
        // The native button predicate only tests which side of the door the
        // approach is on. Share its wiring traversal within this search only.
        if (point.Gap is not { ConnectedDoor: { } door } gap || !approach.HasValue ||
            point.Region.Key.Hull is not { Submarine: { } sub } hull || !NativeDoorAccess)
        { return finder.GetSingleNodePenalty(View(point)); }
        // Integrated controls never consult the button-side predicate.
        var offset = approach.Value - door.Item.WorldPosition;
        var key = (gap, door.HasIntegratedButtons ? 0 : Math.Sign(door.IsHorizontal ? offset.Y : offset.X));
        doorCosts ??= new(ExpectedDoors);
        if (!doorCosts.TryGetValue(key, out var penalty))
        {
            // The unpatched single-node check reads only traversability, cave
            // blockage and the connected gap. A fresh interior waypoint has no
            // open gaps and cannot be cave-blocked. Keep this scratch node
            // private to this query, separate from filters and the returned path.
            if (doorProbe?.Waypoint.Submarine != sub)
            { doorProbe = new PathNode(PathViews.Location(point.World,sub,hull)); }
            doorProbe.Waypoint.ConnectedGap = gap;
            doorCosts[key] = penalty = finder.GetSingleNodePenalty(doorProbe);
        }
        return penalty;
    }

    internal bool AllowsStack(Region from, Vector2 at, List<Gap> doors, AgentShape shape,
        out Door? blocker, out int cuts, ISpatialEntity? protectedGoal = null)
    {
        blocker = null;
        cuts = 0;
        var approach = from.Key.Hull!.WorldPosition;
        using var scope = new DoorApproachPenalty.Scope(approach);
        foreach (var gap in doors)
        {
            var door = gap.ConnectedDoor;
            if (door.CanBeTraversed) { continue; }
            var point = new RoutePoint(from,at,gap);
            if (!PassesFilter(point) || NavigationWorld.ConflictingToggle(gap,doors)) { return false; }
            var actor = shape.Actor!;
            if (NavigationWorld.Instance.DoorAllowed(door,actor) &&
                (CanApproachBlockedDoors || SinglePenalty(point,approach) is float cost && float.IsFinite(cost)))
            { continue; }
            if (!shape.PlanStackCuts || protectedGoal == door.Item || protectedGoal == gap ||
                !NavigationWorld.CanCutSection(door,actor)) { return false; }
            blocker ??= door;
            cuts++;
        }
        return true;
    }

    private Ladder? lastLadder;
    private bool lastInteraction;
    private bool? nativeInteraction;

    // IsInteractable enumerates held components. Nearby edges often sample
    // the same ladder. Never share this result with a nested or later query.
    internal bool CanUseLadder(Ladder ladder, Character actor)
    {
        if (!PlainInterior || actor != NativeActor ||
            !(nativeInteraction ??= Interactable != null && Harmony.GetPatchInfo(Interactable)?.Owners.Any() != true))
        { return ladder.Item.IsInteractable(actor); }
        if (lastLadder != ladder)
        {
            lastInteraction = ladder.Item.IsInteractable(actor);
            lastLadder = ladder;
        }
        return lastInteraction;
    }

    internal NavAction? EnvironmentAction(RoutePoint from, RoutePoint to)
    {
        if (NativeActor is not { } actor || Math.Abs(to.World.Y - from.World.Y) <= 0.01f ||
            from.Region.Key.Hull == null || to.Region.Key.Hull == null) { return null; }
        var a = from.Region.ToLocal(from.World);
        var b = to.Region.ToLocal(to.World);
        if (from.Region.LadderAt(a) is Ladder ladder && ladder == to.Region.LadderAt(b) &&
            actor.CanClimb && CanUseLadder(ladder,actor)) { return NavAction.Climb; }
        if (actor.AnimController.CanWalk && from.Region.StairsAt(a) is Structure stairs &&
            stairs == to.Region.StairsAt(b) && !stairs.IsDisabled) { return NavAction.Stairs; }
        return null;
    }

    internal void AddEnvironmentLines(Region region, List<Portal> lines)
    {
        if (region.Key.Hull == null || NativeActor is not { } actor) { return; }
        Environment?.AddLines(region.Key.Hull,lines);
        if (actor.CanClimb)
        {
            foreach (var ladder in region.Ladders)
            {
                if (ladder.Item.IsHidden || !CanUseLadder(ladder,actor)) { continue; }
                var bounds = ladder.Item.WorldRect;
                float x = ladder.Item.WorldPosition.X;
                lines.Add(new(new(x, bounds.Y - bounds.Height), new(x, bounds.Y)));
            }
        }
        if (actor.AnimController.CanWalk)
        {
            foreach (var (stairs, line) in region.StairRuns)
            {
                if (!stairs.IsDisabled) { lines.Add(new(region.ToWorld(line.A), region.ToWorld(line.B))); }
            }
        }
    }

    internal float DirectCrouchCost(RoutePoint from, RoutePoint to)
    {
        // Both endpoints are on the crouched support layer. The
        // environment review must see hazards encountered in either posture.
        var delta = to.World - from.World;
        if (!CanUseShortcut(allowInsideOnly:true) || !NativeInterior || Math.Abs(delta.Y) > Math.Abs(delta.X) || EnvironmentAction(from,to).HasValue)
        { return float.PositiveInfinity; }
        var low = new QueryPolicy(finder,frame,width,outside,start,end,filter,crouching:true) { evaluator = Environment };
        if (start != null && !low.Endpoint(from.Region,from.World,true) ||
            end != null && !low.Endpoint(to.Region,to.World,false))
        { return float.PositiveInfinity; }
        float cost = low.DirectCost(from,to);
        // A penalized segment may have a safer crouching detour. Leave that
        // choice to the full posture search instead of accepting the shortcut.
        return cost <= ConvertUnits.ToSimUnits(delta.Length()) / low.movement!.Value.Walk
            ? cost : float.PositiveInfinity;
    }

    internal float DirectCost(RoutePoint from, RoutePoint to)
    {
        if (!CanUseShortcut(crouching) || NativeActor is not { AnimController.CanWalk: true } actor ||
            from.Region != to.Region || from.Region.Key.Hull == null || from.Gap != null || to.Gap != null)
        { return float.PositiveInfinity; }
        var action = EnvironmentAction(from,to);
        var delta = to.World - from.World;
        if (!action.HasValue && delta.Y > Math.Abs(delta.X))
        { return CanWalkDirectlyUp && Region.IsDirectAscent(from,to,actor) ? Step(from,to) : float.PositiveInfinity; }
        if (!action.HasValue && -delta.Y > Math.Abs(delta.X) && ConvertUnits.ToSimUnits(-delta.Y) > actor.AnimController.ImpactTolerance / 2)
        { return float.PositiveInfinity; }
        var region = from.Region;
        return region.CoversWalkingSegment(from.World,to.World,useLadder: action == NavAction.Climb,actor:actor)
            ? Step(from,to) : float.PositiveInfinity;
    }

    // For the unmodified native edge predicate the only extra veto inside
    // one submarine is an unsupported ascent. Preserve the callback whenever
    // rounding to integer waypoint positions could change that decision.
    private bool NeedsClimbCheck(RoutePoint a, RoutePoint b)
    {
        float rise = b.World.Y - a.World.Y;
        if (rise < WayPoint.LadderWaypointInterval * 0.8f - 2 ||
            rise < Math.Abs(b.World.X - a.World.X) - 2 ||
            b.World.Y < b.Region.Key.Hull!.WorldSurface - 2) { return false; }
        Vector2 from = a.World - a.Region.Offset, to = b.World - b.Region.Offset;
        if (a.Region.StairsAt(from) != null || b.Region.StairsAt(to) != null) { return false; }
        var ladder = b.Region.LadderAt(to) ?? a.Region.LadderAt(from);
        if (ladder != null && NativeActor is { CanClimb: true } actor && CanUseLadder(ladder,actor)) { return false; }
        // DirectAscentPenalty would split a proven, gap-free walking segment
        // into short steps. None can trigger the native climb veto, even rounded.
        return AscentStep + 2 >= WayPoint.LadderWaypointInterval * 0.8f ||
            !CanWalkDirectlyUp || !Region.IsDirectAscent(a,b,NativeActor);
    }

    private bool Climbs(RoutePoint a, RoutePoint b) =>
        a.Region.Ladders.Count != 0 && b.Region.Ladders.Count != 0 &&
        Math.Abs(b.World.Y - a.World.Y) > 0.01f &&
        a.Region.LadderAt(a.Region.ToLocal(a.World)) is Ladder ladder &&
        b.Region.LadderAt(b.Region.ToLocal(b.World)) == ladder &&
        NativeActor is { CanClimb: true } actor && CanUseLadder(ladder,actor);

    internal float Step(RoutePoint a, RoutePoint b, RoutePoint? passageApproach = null, bool ignoreDoorAccess = false)
    {
        if (crouching && (a.Region.Key.Hull == null || b.Region.Key.Hull == null))
        { return float.PositiveInfinity; }
        float exposure = ConvertUnits.ToSimUnits(Vector2.Distance(a.World,b.World));
        if (DistanceOnly) { return exposure; }
        var origin = a.Region.Key.Hull;
        bool nativeStep = origin?.Submarine != null && origin.Submarine == b.Region.Key.Hull?.Submarine &&
            PlainInterior && !NeedsClimbCheck(a,b);
        float cost;
        if (nativeStep && a.Region == b.Region && b.Gap == null)
        {
            if (exposure == 0) { return 0; }
            var travel = new RouteCost();
            var rates = movement!.Value;
            bool climb = Climbs(a,b);
            IntegrateRoom(origin!,a.World,b.World,exposure,rates,climb,ref travel);
            cost = travel.Total;
        }
        else { cost = PassageStep(a,b,passageApproach,ignoreDoorAccess,nativeStep,exposure); }
        if (!NavigationSettings.Environment && origin != null && exposure > 0 && float.IsFinite(cost) &&
            (origin.FireSources.Count > 0 || origin.WaterVolume > 0) && UsesCrewRates && NativeNodes)
        {
            cost += VanillaHazardCost(a,origin);
        }
        return cost;
    }

    private float VanillaHazardCost(RoutePoint source, Hull room)
    {
        // Vanilla charges the source hull per edge. A level, gap-free sample
        // isolates its fire, water and pressure terms from movement and door costs.
        // Equipment and hull state are stable only for this search.
        vanillaHazards ??= new();
        if (vanillaHazards.TryGetValue(room,out float cost)) { return cost; }
        var node = View(source with { Gap = null });
        cost = Math.Max(0, finder.GetNodePenalty!(node,node) ?? 0) / movement!.Value.Fastest;
        if (cost > 0) { sawVanillaHazard = true; }
        return vanillaHazards[room] = cost;
    }

    private float PassageStep(RoutePoint a, RoutePoint b, RoutePoint? passageApproach, bool ignoreDoorAccess,
        bool nativeStep, float exposure)
    {
        var origin = a.Region.Key.Hull;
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
        // Skip vanilla's speculative button check only for the native crew
        // callbacks. Filters, costs and the returned path still see the door.
        bool deferAccess = b.Gap?.ConnectedDoor is { CanBeTraversed: false } &&
            (ignoreDoorAccess || CanApproachBlockedDoors);
        var destination = openWall || deferAccess ? b with { Gap = null } : b;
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
            bool climb = Climbs(a,b);
            IntegratePassage(origin, b.Region.Key.Hull, a.World,b.World,exposure,rates,climb,ref cost);
            AddDoorTime(a.Gap?.ConnectedDoor,b.Gap?.ConnectedDoor,ref cost);
            return cost.Total + Math.Max(0,singleCost.Value) / rates.Fastest;
        }
        var destinationView = HasCallbacks ? View(destination) : null;
        var sourceView = !vanillaHelm && finder.GetNodePenalty != null ? View(a) : null;
        float? penalty = sourceView != null && !nativeStep ? finder.GetNodePenalty!(sourceView,destinationView!) : singleCost;
        if (!penalty.HasValue && CanWalkDirectlyUp && Region.IsDirectAscent(a,b,NativeActor))
        {
            penalty = DirectAscentPenalty(a,destination);
        }
        if (!penalty.HasValue || !float.IsFinite(penalty.Value))
        { BlockedReason = "Movement or edge callback rejected passage"; return float.PositiveInfinity; }
        // Step scores hazards once for both paths. Keep the full callback result
        // when a custom node predicate prevents isolating vanilla room costs.
        if (UsesCrewRates && origin != null && (NavigationSettings.Environment || NativeNodes)) { penalty = singleCost; }
        var result = new RouteCost();
        if (deferAccess && movement.HasValue) { AddDoorTime(a.Gap?.ConnectedDoor,b.Gap?.ConnectedDoor,ref result); }
        Accumulate(sourceView?.Waypoint, destinationView?.Waypoint, a.Region.Key.Hull, b.Region.Key.Hull,
            a.World,b.World,exposure,ref result);
        return result.Total + Math.Max(0, penalty.Value) / (movement?.Fastest ?? 1);
    }

    private void IntegrateRoom(Hull room, Vector2 a, Vector2 b, float distance, MovementRates rates,
        bool climb, ref RouteCost result)
    {
        float dry = climb ? b.Y < a.Y ? rates.Descend : rates.Climb : rates.Walk;
        float swim = climb ? dry : rates.Swim;
        if (Environment is { } env)
        {
            env.Integrate(room,a,b,distance,dry,swim,ref result);
            return;
        }
        // Water still changes travel speed when exposure scoring is disabled.
        float wet = room.WaterVolume > 0 ? FloodingCost.Fraction(a.Y,b.Y,room.WorldSurface) : 0;
        result.Travel += distance * ((1 - wet) / dry + wet / swim);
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
        if (origin != null) { IntegrateRoom(origin,a,mid,distance/2,rates,climb,ref result); }
        else { result.Travel += distance/(2*wet); }
        if (endRoom != null) { IntegrateRoom(endRoom,mid,b,distance/2,rates,climb,ref result); }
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
                NativeActor is { CanClimb: true } actor && CanUseLadder(ladder,actor);
            if (UsesCrewRates && (origin != null || endRoom != null))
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

    private const float AscentStep = 32;

    private float? DirectAscentPenalty(RoutePoint from, RoutePoint to)
    {
        var previous = from;
        float penalty = 0;
        int segments = (int)Math.Ceiling((to.World.Y - from.World.Y) / AscentStep);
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
