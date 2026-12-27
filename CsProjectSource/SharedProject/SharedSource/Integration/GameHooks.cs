using System.Reflection;
using System.Reflection.Emit;
using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

[HarmonyPatch(typeof(AIObjectiveManager), "GetCurrentObjective")]
internal static class CommandObjectivePriority
{
    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
    {
        var order = AccessTools.PropertyGetter(typeof(AIObjectiveManager),nameof(AIObjectiveManager.CurrentOrder));
        var priority = AccessTools.PropertyGetter(typeof(AIObjective),nameof(AIObjective.Priority));
        var score = AccessTools.DeclaredMethod(typeof(CommandObjectivePriority), nameof(SelectionScore));
        bool readingOrder = false, patched = false;
        foreach (var instruction in instructions)
        {
            if (!patched && readingOrder && instruction.Calls(priority))
            {
                // Substitute only the score used against the top autonomous task.
                // Vanilla still ranks orders and handles ties, selection events and sync.
                instruction.opcode = OpCodes.Call;
                instruction.operand = score;
                patched = true;
            }
            readingOrder = instruction.Calls(order);
            yield return instruction;
        }
        if (!patched) { PathFindingOverhaul.Console.NewMessage("PathFindingOverhaul could not locate the AI order priority comparison. Using vanilla priorities."); }
    }

    private static float SelectionScore(AIObjective order)
    {
        if (!NavigationSettings.Crew || order.objectiveManager.ForcedOrder != null || !order.character.IsOnPlayerTeam)
        { return order.Priority; }
        if (!(order.Priority > 0) || order.Abandon || !order.IsAllowed ||
            order is AIObjectiveGoTo { Target: null or Entity { Removed: true } } or
                AIObjectiveGoTo { IgnoreIfTargetDead: true, Target: Character { IsDead: true } } ||
            order.IsCompleted || order.Abandon || !order.CanBeCompleted)
        { return float.NegativeInfinity; }
        int score = NavigationSettings.OrderScore;
        return score == -1 ? order.Priority : score;
    }
}

[HarmonyPatch(typeof(PathFinder), MethodType.Constructor, typeof(List<WayPoint>), typeof(bool))]
internal static class FinderConstructor
{
    // Only skip graph construction when every possible owner uses the mesh.
    static void Prefix(ref List<WayPoint> wayPoints, bool isCharacter)
    {
        if (isCharacter ? NavigationSettings.Creatures : NavigationSettings.Autopilot) { wayPoints = []; }
    }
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
        if (!NavigationSettings.UseMesh(__instance)) { return true; }
        bool steering = RouteInvalidation.TakeSteeringQuery(__instance, start, end, currentPath);
        __result = Navigator.Find(__instance, start, end, hostSub, minGapSize, startNodeFilter, endNodeFilter, nodeFilter,
            outsideNodePenalty, startHull, checkVisibility, errorMsgStr ?? "Path query", currentStairs: currentStairs,
            currentPath: currentPath, allowSegments: steering);
        return false;
    }
}

[HarmonyPatch(typeof(Submarine), nameof(Submarine.GenerateOutdoorNodes))]
internal static class LegacyOutdoorGraph
{
    static bool Prefix(Submarine __instance)
    {
        if (!NavigationSettings.Creatures || !NavigationSettings.Autopilot) { return true; }
        __instance.outdoorNodes = [];
        return false;
    }
}

[HarmonyPatch(typeof(MapEntity), nameof(MapEntity.UpdateAll))]
internal static class GeometryQueue
{
    static void Postfix()
    {
        if (NavigationSettings.Core) { NavigationWorld.Instance.RebuildPending(); }
    }
}

[HarmonyPatch(typeof(Submarine), nameof(Submarine.Unload))]
internal static class UnloadHook
{
    static void Prefix() => PathFindingOverhaul.ResetRound();
}

[HarmonyPatch(typeof(Character), nameof(Character.Remove))]
internal static class RemovedCharacter
{
    static void Postfix(Character __instance)
    {
        NavigationWorld.Instance.Forget(__instance);
        AvoidanceWorld.Forget(__instance);
    }
}

[HarmonyPatch(typeof(Submarine), nameof(Submarine.Remove))]
internal static class RemovedSubmarine
{
    static void Prefix(Submarine __instance)
    {
        NavigationWorld.Instance.RemoveSubmarine(__instance);
        AvoidanceWorld.Clear();
    }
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
        if (!NavigationSettings.Core) { return; }
        if (entity is Item item && item.GetComponent<Ladder>() == null && item.GetComponent<Door>() == null &&
            item.GetComponent<SelectiveColliderComponent>() == null && item.body?.FarseerBody?.BodyType != BodyType.Static) { return; }
        NavigationWorld.Instance.Invalidate(entity);
    }
}

[HarmonyPatch(typeof(AIObjectiveExploreOutside), "StartExploration")]
internal static class ExploreCandidates
{
    // Only the outward leg belongs to the station. Equipment searches and
    // emergency returns keep their own permissions, even during a dive.
    static void Postfix(AIObjectiveExploreOutside __instance)
    {
        if (!NavigationSettings.Crew || __instance.homeSub is not { Info.IsOutpost: true } home ||
            __instance.goToObjective is not { } move) { return; }

        var existing = move.ExtraNodeFilter;
        move.ExtraNodeFilter = node =>
            (node.Waypoint.CurrentHull is not { } room || room.Submarine == home) &&
            (existing == null || existing(node));
    }

    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions) =>
        EventNavigationLocations.ReplaceWayPointList(instructions,
            AccessTools.Method(typeof(ExploreCandidates), nameof(Candidates)));

    private static List<WayPoint> Candidates(AIObjectiveExploreOutside objective)
    {
        if (!NavigationSettings.Core) { return WayPoint.WayPointList; }
        var c = objective.character;
        var result = new List<WayPoint>();
        var shape = AgentShape.ForCharacter(c.AIController);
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
        if (!NavigationSettings.Core || spawnType != SpawnType.Path) { return true; }
        // A mesh location cannot satisfy an author-specified job or tag.
        if (assignedJob != null || !string.IsNullOrEmpty(spawnPointTag)) { __result = null; return false; }
        var rng = useSyncedRand ? Rand.RandSync.ServerAndClient : Rand.RandSync.Unsynced;
        __result = Pick(sub, ignoreSubmarine, rng);
        return false;
    }

    internal static WayPoint? Pick(Submarine? sub, bool ignoreSubmarine, Rand.RandSync rng)
    {
        var faces = new List<Face>();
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
        if (faces.Count == 0) { return null; }
        var face = faces[Rand.Range(0, faces.Count, rng)];
        return PathViews.Create(face.Region, face.Region.ToWorld(face.Center));
    }
}
