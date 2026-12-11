using System.Reflection;
using System.Reflection.Emit;
using System.Diagnostics;
using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

[HarmonyPatch(typeof(AIObjectiveManager), "GetCurrentObjective")]
internal static class CommandObjectivePriority
{
    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
    {
        var order = AccessTools.PropertyGetter(typeof(AIObjectiveManager),nameof(AIObjectiveManager.CurrentOrder));
        var priority = AccessTools.PropertyGetter(typeof(AIObjective),nameof(AIObjective.Priority));
        var rank = AccessTools.DeclaredMethod(typeof(CommandObjectivePriority),nameof(SelectionPriority));
        bool readingOrder = false, patched = false;
        foreach (var instruction in instructions)
        {
            if (!patched && readingOrder && instruction.Calls(priority))
            {
                // Change only the order-versus-autonomy comparison. Keep
                // manual order sorting, selection events and priority values.
                instruction.opcode = OpCodes.Call;
                instruction.operand = rank;
                patched = true;
            }
            readingOrder = instruction.Calls(order);
            yield return instruction;
        }
        if (!patched) { PathFindingRework.Console.NewMessage("PathFindingRework could not locate the AI order priority comparison."); }
    }

    private static float SelectionPriority(AIObjective order)
    {
        if (!(order.Priority > 0) || order.Abandon || !order.IsAllowed ||
            order is AIObjectiveGoTo { Target: null or Entity { Removed: true } } or
                AIObjectiveGoTo { IgnoreIfTargetDead: true, Target: Character { IsDead: true } } ||
            order.IsCompleted || order.Abandon || !order.CanBeCompleted)
        { return float.NegativeInfinity; }
        return float.PositiveInfinity;
    }
}

[HarmonyPatch(typeof(PathFinder), MethodType.Constructor, typeof(List<WayPoint>), typeof(bool))]
internal static class FinderConstructor
{
    // Let the original constructor initialize its private state without subscribing to map entities.
    static void Prefix(ref List<WayPoint> wayPoints) => wayPoints = [];
}

[HarmonyPatch(typeof(PathFinder), nameof(PathFinder.FindPath), typeof(Vector2), typeof(Vector2), typeof(Submarine),
    typeof(string), typeof(float), typeof(Func<PathNode, bool>), typeof(Func<PathNode, bool>), typeof(Func<PathNode, bool>),
    typeof(bool), typeof(float), typeof(Structure), typeof(SteeringPath), typeof(Hull))]
internal static class FinderHook
{
    static bool Prefix(PathFinder __instance, Vector2 start, Vector2 end, Submarine hostSub, string errorMsgStr, float minGapSize,
        Func<PathNode, bool> startNodeFilter, Func<PathNode, bool> endNodeFilter, Func<PathNode, bool> nodeFilter,
        bool checkVisibility, float outsideNodePenalty, Hull startHull, Structure currentStairs, SteeringPath currentPath, ref SteeringPath __result)
    {
        __result = Navigator.Find(__instance, start, end, hostSub, minGapSize, startNodeFilter, endNodeFilter, nodeFilter,
            outsideNodePenalty, startHull, checkVisibility, errorMsgStr ?? "Path query", currentStairs: currentStairs, currentPath: currentPath);
        return false;
    }
}

[HarmonyPatch(typeof(PathFinder), "FindPath", typeof(PathNode), typeof(PathNode), typeof(Func<PathNode, bool>), typeof(string), typeof(float), typeof(float))]
internal static class LegacySearch
{
    internal static long Calls;
    static void Prefix() => Calls++;
}

[HarmonyPatch(typeof(Level), "Generate", typeof(bool), typeof(Location), typeof(Location))]
internal static class LegacyNavigationPoints
{
    private static readonly HashSet<WayPoint> pending = new();
    private static readonly HashSet<WayPoint> scanCandidates = new();
    // Terrain, modules and docking still use the temporary graph during generation.
    static void Postfix(Level __instance) => RemoveNavigationPoints(__instance);

    internal static void RemoveNavigationPoints(Level? level)
    {
        pending.Clear();
        Remove(level, MapEntity.MapEntityList.OfType<WayPoint>());
    }

    private static void Remove(Level? level, IEnumerable<WayPoint> candidates)
    {
        var removed = candidates.Where(w => !w.Removed && (w.SpawnType & ~SpawnType.Disabled) == SpawnType.Path && !w.Tags.Any()).ToHashSet();
        if (removed.Count == 0) { return; }
        foreach (var scan in ScanMissions())
        {
            // Scan missions transmit real waypoint IDs. Keep candidates until the
            // server has selected targets or the client has read the initial packet.
            if (scan.scanTargets.Count == 0)
            { scanCandidates.UnionWith(removed.Where(w => w.Submarine?.Info.IsRuin == true && w.CurrentHull != null)); }
            removed.ExceptWith(scan.scanTargets.Keys);
        }
        removed.ExceptWith(scanCandidates);
        foreach (var sub in Submarine.Loaded)
        {
            sub.ForcedOutpostModuleWayPoints?.RemoveAll(removed.Contains);
            if (sub.WreckAI is not { } wreck) { continue; }
            // Thalamus keeps cell spawn positions for the lifetime of the wreck.
            for (int i = 0; i < wreck.wayPoints.Count; i++)
            {
                var wp = wreck.wayPoints[i];
                if (removed.Contains(wp)) { wreck.wayPoints[i] = PathViews.Location(wp.WorldPosition, wp.Submarine, wp.CurrentHull); }
            }
        }
        if (level != null)
        {
            foreach (var tunnel in level.Tunnels) { tunnel.WayPoints.RemoveAll(removed.Contains); }
            foreach (var cave in level.Caves)
                foreach (var tunnel in cave.Tunnels) { tunnel.WayPoints.RemoveAll(removed.Contains); }
        }
        foreach (var point in removed) { point.Remove(); }
    }

    private static IEnumerable<ScanMission> ScanMissions() =>
        (GameMain.GameSession?.Missions ?? []).Concat(GameMain.GameSession?.GameMode?.Missions ?? []).OfType<ScanMission>().Distinct();

    internal static void Clear() { pending.Clear(); scanCandidates.Clear(); }
    internal static void Flush()
    {
        var level = Level.Loaded;
        if (level is not { Generating: false } && !NavigationWorld.Instance.IsEditorTest) { return; }
        if (scanCandidates.Count != 0 && ScanMissions().All(s => s.scanTargets.Count != 0))
        { pending.UnionWith(scanCandidates); scanCandidates.Clear(); }
        if (pending.Count == 0) { return; }
        Remove(level, pending);
        pending.Clear();
    }

    [HarmonyPatch]
    private static class NewPoints
    {
        static IEnumerable<MethodBase> TargetMethods() => typeof(WayPoint).GetConstructors(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
        static void Postfix(WayPoint __instance)
        {
            if (Level.Loaded is { Generating: false } || NavigationWorld.Instance.IsEditorTest) { pending.Add(__instance); }
        }
    }
}

[HarmonyPatch(typeof(Submarine), nameof(Submarine.GenerateOutdoorNodes))]
internal static class LegacyOutdoorGraph
{
    static bool Prefix(Submarine __instance)
    {
        __instance.outdoorNodes = [];
        return false;
    }
}

[HarmonyPatch(typeof(IndoorsSteeringManager), "CalculateSteeringSeek")]
internal static class RouteInvalidation
{
    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result)
    {
        var previous = __instance.CurrentPath;
        if (previous != null && Navigator.Routes.TryGetValue(previous, out var route) && !route.Valid(previous))
        {
            Navigator.Invalidated(__instance.PathFinder);
            __instance.ResetPath();
            __instance.findPathTimer = -1;
            previous = null;
        }
        if (!FrameBudget.Available && __instance.findPathTimer <= 0)
        {
            if (previous == null || previous.Finished || previous.Unreachable) { __result = Vector2.Zero; return false; }
            __instance.findPathTimer = (float)Timing.Step;
        }
        return true;
    }
}

[HarmonyPatch(typeof(HumanAIController), nameof(HumanAIController.Update))]
internal static class CrouchRouteSteering
{
    static void Postfix(HumanAIController __instance)
    {
        if (__instance.SteeringManager is not IndoorsSteeringManager steering ||
            __instance.Character is not { IsClimbing: false, AnimController: HumanoidAnimController { InWater: false } anim } ||
            steering.CurrentPath is not { Unreachable: false } path ||
            !Navigator.Routes.TryGetValue(path, out var route) || !route.NeedsCrouch(path) ||
            path.Finished && Math.Abs(anim.TargetMovement.X) < 0.01f) { return; }
        anim.Crouching = true;
    }
}

[HarmonyPatch(typeof(IndoorsSteeringManager), "GetDiffAndAdvance")]
internal static class DropSteering
{
    [HarmonyPriority(Priority.High)]
    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result)
    {
        if (__instance.character is not { IsClimbing: false, AnimController: HumanoidAnimController { InWater: false } anim } actor ||
            __instance.CurrentPath is not { Unreachable: false, CurrentNode: WayPoint current } path ||
            !Navigator.Routes.TryGetValue(path,out var route)) { return true; }

        int index = path.CurrentIndex;
        if (!CanDrop(route,index,actor,anim,out var diff))
        {
            if (current.ConnectedGap != null || current.Ladders != null ||
                Math.Abs(current.WorldPosition.X - actor.WorldPosition.X) > ExitReach(route) ||
                Math.Abs(current.WorldPosition.Y - actor.WorldPosition.Y) > route.Shape.Top - route.Shape.Bottom ||
                !CanDrop(route,index + 1,actor,anim,out diff) ||
                route.Steps[index + 1].DropSurface is { IsPlatform: false } stairs && current.Stairs != stairs) { return true; }
            path.SkipToNextNode();
        }
        __result = ConvertUnits.ToSimUnits(new Vector2(Math.Clamp(diff.X,-32,32),Math.Min(diff.Y,-24)));
        return false;
    }

    internal static bool CanDrop(RouteRecord route, int index, Character actor, HumanoidAnimController anim, out Vector2 diff)
    {
        diff = default;
        if ((uint)index >= (uint)route.Steps.Length || route.Steps[index] is not { DropSurface: Structure surface } step ||
            !OnDropSurface(anim,surface)) { return false; }
        diff = step.Target.WorldPosition - actor.WorldPosition;
        // Route waypoints are rounded to display units.
        return diff.Y < -1 && ConvertUnits.ToSimUnits(-diff.Y) <= anim.ImpactTolerance / 2 &&
            (!surface.IsPlatform || Math.Abs(diff.X) <= ExitReach(route));
    }

    internal static bool OnDropSurface(HumanoidAnimController anim, Structure surface) => !surface.Removed &&
        (surface.IsPlatform ? anim.floorFixture?.Body.UserData == surface : anim.Stairs == surface);

    private static float ExitReach(RouteRecord route) => Math.Max(16,(route.Shape.Right - route.Shape.Left) / 2f);
}

[HarmonyPatch(typeof(HumanAIController), nameof(HumanAIController.Update))]
internal static class DropPlatformCollision
{
    static void Postfix(HumanAIController __instance)
    {
        if (__instance.SteeringManager is not IndoorsSteeringManager { CurrentPath: { Unreachable: false, Finished: false } path } ||
            __instance.Character is not { IsClimbing: false, AnimController: HumanoidAnimController { InWater: false } anim } actor ||
            !Navigator.Routes.TryGetValue(path,out var route) || (uint)path.CurrentIndex >= (uint)route.Steps.Length ||
            route.Steps[path.CurrentIndex].DropSurface is not { } surface || !DropSteering.OnDropSurface(anim,surface)) { return; }

        if (DropSteering.CanDrop(route,path.CurrentIndex,actor,anim,out _)) { anim.IgnorePlatforms = true; }
        else if (surface.IsPlatform) { anim.IgnorePlatforms = false; }
    }
}

[HarmonyPatch(typeof(IndoorsSteeringManager), "CheckDoorsInPath")]
internal static class DoorRejection
{
    static void Prefix(IndoorsSteeringManager __instance, out bool __state)
        => __state = __instance.CurrentPath is { Unreachable: false };

    static void Postfix(IndoorsSteeringManager __instance, bool __state)
    {
        if (!__state || __instance.CurrentPath is not { Unreachable: true } path ||
            __instance.character is not { AIController: HumanAIController } actor ||
            !Navigator.Routes.TryGetValue(path,out var route)) { return; }
        var node = path.NextNode?.ConnectedDoor != null ? path.NextNode : path.CurrentNode;
        if (node?.ConnectedDoor is Door door && !route.IsNearDoor(actor,door,node.WorldPosition))
        {
            path.Unreachable = false;
        }
    }
}

[HarmonyPatch(typeof(IndoorsSteeringManager), "GetDiffAndAdvance")]
internal static class DoorApproachSteering
{
    [HarmonyPriority(Priority.First)]
    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result)
    {
        if (__instance.CurrentPath is not { Unreachable: false } path ||
            !Navigator.Routes.TryGetValue(path,out var route) || route.BlockedDoor is not Door door ||
            __instance.character is not Character actor) { return true; }
        var approach = path.Nodes[^1];
        if (actor.CurrentHull == approach.CurrentHull && route.IsNearDoor(actor,door,approach.WorldPosition))
        {
            __result = Vector2.Zero;
            var gap = door.LinkedGap;
            if (NavigationWorld.Usable(gap,0,route.Shape))
            {
                var waypoint = PathViews.Location(approach.WorldPosition,approach.Submarine,approach.CurrentHull);
                waypoint.ConnectedGap = gap;
                if (__instance.PathFinder.GetSingleNodePenalty(new PathNode(waypoint)).HasValue)
                {
                    Navigator.Invalidated(__instance.PathFinder);
                    __instance.ResetPath();
                    __instance.findPathTimer = -1;
                    return false;
                }
            }
            path.Unreachable = true;
            Navigator.Failures.AddOrUpdate(path,$"[Abandoned] Door {door.Item.ID} cannot be crossed");
            return false;
        }
        if (!path.Finished) { return true; }
        __result = ConvertUnits.ToSimUnits(approach.WorldPosition - actor.WorldPosition);
        return false;
    }
}

[HarmonyPatch(typeof(IndoorsSteeringManager), "GetDiffAndAdvance")]
internal static class DirectAscentSteering
{
    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result)
    {
        if (__instance.character is not { AnimController: HumanoidAnimController { InWater: false, CanWalk: true }, IsClimbing: false } actor ||
            __instance.CurrentPath is not { Unreachable: false, Finished: false } path ||
            !Navigator.Routes.TryGetValue(path, out var route)) { return true; }
        while (path.CurrentIndex < route.Steps.Length && route.Steps[path.CurrentIndex].Action == NavAction.Ascend &&
            path.CurrentNode is WayPoint node)
        {
            Vector2 diff = node.WorldPosition - actor.WorldPosition;
            bool atHeight = diff.Y <= 8;
            if (atHeight && Math.Abs(diff.X) <= 12)
            {
                path.SkipToNextNode();
                continue;
            }
            __result = ConvertUnits.ToSimUnits(new Vector2(Math.Clamp(diff.X, -24, 24), atHeight ? 0 : 32));
            return false;
        }
        return true;
    }
}

[HarmonyPatch]
internal static class DoorApproachPenalty
{
    [ThreadStatic] private static Vector2? approach;

    internal readonly struct Scope : IDisposable
    {
        private readonly Vector2? previous;

        internal Scope(Vector2? position)
        {
            previous = approach;
            approach = position;
        }

        public void Dispose() => approach = previous;
    }

    // The native door-button filter is a closure inside GetSingleNodePenalty.
    static MethodBase TargetMethod() => typeof(IndoorsSteeringManager).GetNestedTypes(BindingFlags.NonPublic)
        .SelectMany(AccessTools.GetDeclaredMethods)
        .Single(m => m.Name == "<GetSingleNodePenalty>b__0" &&
            m.GetParameters() is [{ ParameterType: Type parameter }] && parameter == typeof(Controller));

    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
    {
        var character = AccessTools.DeclaredField(typeof(IndoorsSteeringManager), "character");
        var getter = AccessTools.PropertyGetter(typeof(Entity), nameof(Entity.WorldPosition));
        var replacement = AccessTools.DeclaredMethod(typeof(DoorApproachPenalty), nameof(ApproachPosition));
        bool loadsCharacter = false;
        foreach (var instruction in instructions)
        {
            if (loadsCharacter && instruction.Calls(getter))
            {
                yield return new CodeInstruction(OpCodes.Call, replacement).MoveLabelsFrom(instruction);
            }
            else { yield return instruction; }
            loadsCharacter = instruction.LoadsField(character);
        }
    }

    private static Vector2 ApproachPosition(Character character) => approach ?? character.WorldPosition;
}

[HarmonyPatch(typeof(MapEntity), nameof(MapEntity.UpdateAll))]
internal static class GeometryQueue
{
    static void Postfix()
    {
        LegacyNavigationPoints.Flush();
        NavigationWorld.Instance.RebuildPending();
    }
}

[HarmonyPatch(typeof(GameScreen), nameof(GameScreen.Update))]
internal static class SimulationTime
{
    private static readonly double[] samples = new double[512];
    private static int count, index;
    internal static long Ticks, OverBudget, NavigationOverBudget;
    internal static double Peak, NavigationPeak;
    private static long tickStart, navigationTicks, sectionStart;
    private static int depth;
    internal readonly struct Section : IDisposable
    {
        public Section() { if (depth++ == 0) { sectionStart = Stopwatch.GetTimestamp(); } }
        public void Dispose() { if (--depth == 0) { navigationTicks += Stopwatch.GetTimestamp() - sectionStart; } }
    }
    internal static bool HasTime => tickStart == 0 ||
        (Stopwatch.GetElapsedTime(tickStart).TotalMilliseconds < 13 &&
        (navigationTicks + (depth == 0 ? 0 : Stopwatch.GetTimestamp() - sectionStart)) < Stopwatch.Frequency * 0.002);
    internal static double P95 => count == 0 ? 0 : samples.Take(count).Order().ElementAt((int)Math.Ceiling(count * 0.95) - 1);
    internal static void Clear() { count = index = 0; Peak = NavigationPeak = 0; Ticks = OverBudget = NavigationOverBudget = 0; }
    [HarmonyPriority(Priority.First)]
    static void Prefix(out long __state) { tickStart = __state = Stopwatch.GetTimestamp(); navigationTicks = 0; }
    [HarmonyPriority(Priority.Last)]
    static void Postfix(long __state)
    {
        double ms = Stopwatch.GetElapsedTime(__state).TotalMilliseconds;
        samples[index] = ms;
        Ticks++;
        if (ms > 16) { OverBudget++; }
        Peak = Math.Max(Peak, ms);
        double navMs = navigationTicks * 1000.0 / Stopwatch.Frequency;
        NavigationPeak = Math.Max(NavigationPeak, navMs);
        if (navMs > 16) { NavigationOverBudget++; }
        tickStart = 0;
        count = Math.Min(count + 1, samples.Length);
        index = (index + 1) % samples.Length;
    }
}

[HarmonyPatch(typeof(Steering), nameof(Steering.CanSeePosition))]
internal static class HelmShortcut
{
    static void Postfix(Steering __instance, Vector2 worldPosition, ref bool __result)
    {
        if (__result && __instance.SteeringPath is { } path && Navigator.Routes.TryGetValue(path, out var r) &&
            r.Shape.Vessel is Submarine sub)
        { __result = NavigationWorld.Instance.SegmentFits(sub.WorldPosition, worldPosition, r.Shape); }
    }
}

[HarmonyPatch(typeof(SteeringPath), nameof(SteeringPath.CheckProgress))]
internal static class HelmCorner
{
    static void Prefix(SteeringPath __instance, Vector2 worldPosition, ref float minDistance)
    {
        if (__instance.CurrentNode is not WayPoint at || !Navigator.Routes.TryGetValue(__instance,out var route) ||
            route.Shape.Vessel == null) { return; }
        var shape = route.Shape;
        float span = Math.Max(shape.Right-shape.Left,shape.Top-shape.Bottom);
        minDistance = Math.Max(minDistance,Math.Clamp(0.65f*span,1500,3000));
        if (Vector2.DistanceSquared(worldPosition,at.WorldPosition) >= minDistance*minDistance) { return; }
        var next = __instance.NextNode ?? at;
        if (!NavigationWorld.Instance.SegmentFits(worldPosition,next.WorldPosition,shape)) { minDistance = 0; }
    }
}

[HarmonyPatch(typeof(Steering), "UpdateAutoPilot")]
internal static class AutopilotInvalidation
{
    static void Prefix(Steering __instance, float deltaTime)
    {
        if (__instance.SteeringPath is { Finished: false, Unreachable: false } p &&
            Navigator.Routes.TryGetValue(p, out var record))
        {
            if (!record.Valid(p))
            {
                if (__instance.pathFinder != null) { Navigator.Invalidated(__instance.pathFinder); }
                __instance.autopilotRecalculatePathTimer = 0;
            }
            else if (!__instance.navigateTactically && __instance.autopilotRecalculatePathTimer <= deltaTime &&
                __instance.controlledSub is Submarine sub && record.HelmIsAdvancing(p,sub))
            { __instance.autopilotRecalculatePathTimer = Steering.RecalculatePathInterval; }
        }
    }
}

internal static class FrameBudget
{
    private static double frame;
    private static long initialQueries;
    internal static bool Available
    {
        get
        {
            if (frame != Timing.TotalTime) { frame = Timing.TotalTime; initialQueries = Navigator.Queries; }
            return Navigator.Queries - initialQueries < 4 && SimulationTime.HasTime;
        }
    }
}

[HarmonyPatch(typeof(Submarine), nameof(Submarine.Unload))]
internal static class UnloadHook
{
    static void Prefix() => PathFindingRework.ResetRound();
}

[HarmonyPatch(typeof(Character), nameof(Character.Remove))]
internal static class RemovedCharacter
{
    static void Postfix(Character __instance) => NavigationWorld.Instance.Forget(__instance);
}

[HarmonyPatch(typeof(Submarine), nameof(Submarine.Remove))]
internal static class RemovedSubmarine
{
    static void Prefix(Submarine __instance) => NavigationWorld.Instance.RemoveSubmarine(__instance);
}

[HarmonyPatch]
internal static class GeometryChanged
{
    static IEnumerable<MethodBase> TargetMethods()
    {
        yield return AccessTools.Method(typeof(Structure), "UpdateSections");
        yield return AccessTools.PropertySetter(typeof(MapEntity), nameof(MapEntity.HiddenInGame));
        foreach (var type in new[] { typeof(Structure), typeof(Hull), typeof(Gap), typeof(Item) })
        {
            foreach (var method in type.GetMethods(AccessTools.allDeclared))
            {
                if (method.IsStatic || method.IsAbstract) { continue; }
                if (method.Name is "Move" or "set_Rect" or "OnMapLoaded" or "Remove" or "SetDisabled") { yield return method; }
            }
        }
    }
    static void Prefix(MapEntity __instance) => Invalidate(__instance);
    static void Postfix(MapEntity __instance) => Invalidate(__instance);
    private static void Invalidate(MapEntity entity)
    {
        if (entity is Item item && item.GetComponent<Ladder>() == null && item.GetComponent<Door>() == null &&
            item.GetComponent<SelectiveColliderComponent>() == null && item.body?.FarseerBody?.BodyType != BodyType.Static) { return; }
        NavigationWorld.Instance.Invalidate(entity);
    }
}

[HarmonyPatch(typeof(AIObjectiveExploreOutside), "StartExploration")]
internal static class ExploreCandidates
{
    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
    {
        var list = AccessTools.Field(typeof(WayPoint), nameof(WayPoint.WayPointList));
        foreach (var instruction in instructions)
        {
            if (instruction.LoadsField(list))
            {
                yield return new CodeInstruction(OpCodes.Ldarg_0).MoveLabelsFrom(instruction);
                yield return new CodeInstruction(OpCodes.Call, AccessTools.Method(typeof(ExploreCandidates), nameof(Candidates)));
            }
            else { yield return instruction; }
        }
    }
    private static List<WayPoint> Candidates(AIObjectiveExploreOutside objective)
    {
        var c = objective.character;
        var result = new List<WayPoint>();
        var shape = AgentShape.Swimmer(c.AIController.MinGapSize, c.AIController.MinGapSize);
        int scale = RegionKey.TileSize;
        var origin = RegionKey.Ocean(c.WorldPosition);
        int range = (int)Math.Ceiling((double)AIObjectiveExploreOutside.MaxTargetDistance / scale);
        for (int x = -range; x <= range; x++)
            for (int y = -range; y <= range; y++)
            {
                var region = NavigationWorld.Instance.Get(new(null, origin.X + x, origin.Y + y), shape);
                foreach (var face in NavigationWorld.Instance.AvailableFaces(region,shape)) { result.Add(PathViews.Create(region, face.Center)); }
            }
        return result;
    }
}

[HarmonyPatch(typeof(WayPoint), nameof(WayPoint.GetRandom))]
internal static class RandomPathLocation
{
    static bool Prefix(SpawnType spawnType, JobPrefab assignedJob, Submarine sub, bool useSyncedRand, string spawnPointTag, bool ignoreSubmarine, ref WayPoint? __result)
    {
        if (spawnType != SpawnType.Path || assignedJob != null || !string.IsNullOrEmpty(spawnPointTag)) { return true; }
        var faces = new List<Face>();
        var rng = useSyncedRand ? Rand.RandSync.ServerAndClient : Rand.RandSync.Unsynced;
        if (sub == null && Level.Loaded is Level l && l.Tunnels.Count > 0)
        {
            var tunnel = l.Tunnels[Rand.Range(0, l.Tunnels.Count, rng)];
            if (tunnel.Nodes.Count > 0)
            {
                var p = tunnel.Nodes[Rand.Range(0, tunnel.Nodes.Count, rng)];
                var shape = AgentShape.Swimmer(0,0);
                faces.AddRange(NavigationWorld.Instance.AvailableFaces(NavigationWorld.Instance.Geometry(RegionKey.Ocean(new(p.X,p.Y)),shape),shape));
            }
        }
        foreach (var h in Hull.HullList)
        {
            if (h.Submarine != sub && !ignoreSubmarine) { continue; }
            var shape = NavigationWorld.Instance.CrewShape;
            faces.AddRange(NavigationWorld.Instance.AvailableFaces(NavigationWorld.Instance.Geometry(RegionKey.Room(h),shape),shape));
        }
        if (faces.Count == 0) { __result = null; return false; }
        var face = faces[Rand.Range(0, faces.Count, rng)];
        __result = PathViews.Create(face.Region, face.Center + face.Region.Offset);
        return false;
    }
}
