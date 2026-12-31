using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

[HarmonyPatch(typeof(IndoorsSteeringManager), "GetDiffAndAdvance")]
internal static class ObstacleSteering
{
    // Replanning or widening a breach must not restart the work budget.
    private const double ResponseTime = NavigationWorld.DoorResponseTime;
    private sealed class Attempt(double until)
    {
        internal double WaitUntil = until;
        internal int Section = -1;
        internal double NextCheck;
        internal required ObstacleTool Tool;
        internal bool Failed;
    }

    private static readonly ConditionalWeakTable<AIObjective, Dictionary<object,Attempt>> arrivals = new();
    // A task can recreate its GoTo after a failed route. Keep the damage
    // budget on the task, but never carry its aiming or waiting state over.
    private static readonly ConditionalWeakTable<AIObjective, Dictionary<object,double>> workSeconds = new();
    // An autonomous mechanic can restore the first leaf while the cutter is
    // still on the next one. Keep only doors actually hit during this GoTo.
    private sealed class StackWork
    {
        internal Hull? Origin;
        internal readonly HashSet<Item> Damaged = [];
        internal double LastHit;
    }
    private static readonly ConditionalWeakTable<AIObjectiveGoTo, StackWork> stackWork = new();

    [HarmonyPatch(typeof(AIObjectiveRepairItems), "IsValidTarget", new[] { typeof(Item) })]
    private static class DeferStackRepair
    {
        static void Postfix(AIObjectiveRepairItems __instance, Item __0, ref bool __result)
        {
            if (!__result || !NavigationSettings.ClearObstacles || __0.GetComponent<Door>() == null ||
                __instance.objectiveManager.IsOrder(__instance)) { return; }
            foreach (var (move,work) in stackWork)
            {
                if (Timing.TotalTimeUnpaused - work.LastHit > ResponseTime || !work.Damaged.Contains(__0)) { continue; }
                var cutter = move.character;
                if (!cutter.Removed && !cutter.IsDead && cutter.TeamID == __instance.character.TeamID &&
                    cutter.CurrentHull == work.Origin && Movement(cutter) == move)
                {
                    __result = false;
                    return;
                }
            }
        }
    }

    internal static void Clear()
    {
        arrivals.Clear();
        workSeconds.Clear();
        stackWork.Clear();
    }

    private static double Worked(AIObjective move, object obstacle) =>
        workSeconds.TryGetValue(move.objectiveManager.CurrentObjective,out var times)
            ? times.GetValueOrDefault(obstacle) : 0;

    // Avoid an extra use if fixed-step accumulation falls just short of the deadline.
    private static bool Expired(AIObjective move, object obstacle) =>
        Worked(move,obstacle) + 0.0001 >= NavigationSettings.ObstacleBreakSeconds;

    private static AIObjective? Movement(Character? actor) =>
        NavigationSettings.Crew && actor?.AIController is HumanAIController ai
            ? ai.ObjectiveManager.GetActiveObjective() : null;

    // A workstation sends miners and gatherers to a random point outside.
    // Let the outward trip fail and pick another point instead of cutting
    // the station. Equipment searches and the return have their own GoTo.
    internal static bool CanBreakFor(Character actor) =>
        NavigationSettings.ClearObstacles && actor.IsBot && GameMain.NetworkMember is not { IsClient: true } &&
        !(Movement(actor) is AIObjectiveGoTo
            { SourceObjective: AIObjectiveExploreOutside { homeSub.Info.IsOutpost: true } exploration } move &&
            exploration.goToObjective == move);

    internal static void ClearArrival(Character actor, Door door)
    {
        if (Movement(actor) is not { } move || !arrivals.TryGetValue(move,out var attempts) ||
            !attempts.TryGetValue(door.Item,out var attempt)) { return; }
        if (Worked(move,door.Item) == 0) { attempts.Remove(door.Item); }
        else { attempt.WaitUntil = Timing.TotalTimeUnpaused + ResponseTime; }
    }

    // Only exclude another speculative approach. Open doors and newly
    // usable controls still participate in the normal search immediately.
    internal static bool AlreadyTried(Character? actor, object obstacle) =>
        Movement(actor) is { } move && (Expired(move,obstacle) ||
            arrivals.TryGetValue(move,out var attempts) && attempts.TryGetValue(obstacle,out var attempt) && attempt.Failed);

    private static bool Reconsider(IndoorsSteeringManager steering, RouteRecord route)
    {
        if (Movement(steering.character) is not AIObjectiveGoTo move) { return false; }
        var door = route.BlockedDoor;
        var wall = route.BlockedWall;
        var attempts = arrivals.GetOrCreateValue(move);
        double now = Timing.TotalTimeUnpaused;
        object key = wall is { } section ? section.Barrier :
            route.BlockedExterior is { } exterior ? exterior.Obstacle : door!.Item;
        if (Expired(move,key)) { return false; }
        if (!attempts.TryGetValue(key,out var attempt))
        {
            // A timed-out crossing has already had its full response window.
            attempt = new(door is { IsStuck: false, IsJammed: false } &&
                NavigationWorld.Instance.DoorAllowed(door,steering.character) ? now + ResponseTime : now)
            { Tool = route.ApproachTool! };
            attempts.Add(key,attempt);
            // Replan on arrival, then once more after waiting for automation.
            if (now < attempt.WaitUntil) { RouteInvalidation.Discard(steering); return true; }
        }
        if (attempt.Failed) { return false; }
        if (now < attempt.WaitUntil) { return true; }
        if (route.BlockedExterior is { } surface)
        { attempt.Tool.HoldPosition(steering,move,surface); }
        if (wall is { } next && attempt.Section != next.Section)
        {
            attempt.Section = next.Section;
            attempt.NextCheck = 0;
        }
        // Discard forces a fresh search with the actual request's filters.
        // Only a replacement that still ends here can take the next action.
        if (now >= attempt.NextCheck)
        {
            attempt.NextCheck = now + 1;
            // A null path makes an outdoor GoTo swim straight at the ice.
            // At the last node vanilla accepts a forced replacement anyway.
            if (route.BlockedExterior != null && steering.CurrentPath is { IsAtEndNode: true } or { Finished: true })
            { steering.findPathTimer = -1; }
            else { RouteInvalidation.Discard(steering); }
            return true;
        }
        // The leader can move between path refreshes. Pause tool use until
        // the next check above confirms the approach for the new position.
        // A stale destination says nothing about whether this door can open.
        if (move.Target is { } goal && goal is not Entity { Removed: true } &&
            Vector2.DistanceSquared(steering.character.GetRelativeSimPosition(goal),steering.currentTargetPos) > 0.04f * 0.04f)
        { return true; }
        if (!CanClear(steering,move,route) ||
            !attempt.Tool.Operate(steering.character,route,now,out bool progress))
        {
            attempt.Failed = true;
            return false;
        }
        if (attempt.Tool.Working)
        {
            var times = workSeconds.GetOrCreateValue(move.objectiveManager.CurrentObjective);
            times[key] = times.GetValueOrDefault(key) + Timing.Step;
        }
        if (progress && route.BlockedStack != null && door != null)
        {
            var work = stackWork.GetOrCreateValue(move);
            if (work.Origin != move.character.CurrentHull || now - work.LastHit > ResponseTime)
            {
                work.Origin = move.character.CurrentHull;
                work.Damaged.Clear();
            }
            work.LastHit = now;
            work.Damaged.Add(door.Item);
        }
        return true;
    }

    private static bool CanClear(IndoorsSteeringManager steering, AIObjectiveGoTo objective, RouteRecord route)
    {
        var actor = steering.character;
        var door = route.BlockedDoor;
        if (!CanBreakFor(actor) || actor.Removed || actor.IsDead || !actor.CanInteract || actor.IsClimbing ||
            actor.IsIncapacitated || !actor.CanMove || actor.BothHandsDisabled || actor.IsRagdolled ||
            objective is not { Abandon: false, IsCompleted: false, Target: { } target } ||
            target is Entity { Removed: true } || target == door?.Item || target == door?.LinkedGap)
        { return false; }

        if (route.BlockedWall is { } w) { return target != w.Barrier && w.Intact && w.HasLine(actor); }
        if (route.BlockedExterior is { } exterior) { return !ReferenceEquals(target,exterior.Obstacle) && exterior.HasLine(actor); }
        return door is { IsFullyClosed: true, Impassable: false, IsBroken: false } &&
            door.LinkedGap is { } gap && (route.BlockedStack is { } stack
                ? NavigationWorld.Usable(stack,0,route.Shape with { PlanStackCuts = true },ignoreDoorAccess:true)
                : NavigationWorld.Usable(gap,0,route.Shape,ignoreDoorAccess:true)) &&
            WallApproach.CanBreak(door.Item) && door.Item.IsInteractable(actor) && actor.CanSeeTarget(door.Item);
    }

    [HarmonyPriority(Priority.First)]
    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result)
    {
        if (!NavigationSettings.Crew || __instance.CurrentPath is not { Unreachable: false } path ||
            !Navigator.Routes.TryGetValue(path,out var route) || !route.IsApproach ||
            __instance.character is not Character actor) { return true; }
        var approach = path.Nodes[^1];
        var door = route.BlockedDoor;
        if (actor.CurrentHull != approach.CurrentHull) { return true; }
        object key = route.BlockedWall is { } wall ? wall.Barrier :
            route.BlockedExterior is { } exterior ? exterior.Obstacle : door!.Item;
        if (Movement(actor) is not AIObjectiveGoTo move) { return true; }
        var prior = arrivals.TryGetValue(move,out var attempts) ? attempts.GetValueOrDefault(key) : null;
        var tool = route.ApproachTool = prior?.Tool ?? route.ApproachTool ?? new();
        // Give normal doors a chance to open at their controls. A welded
        // hatch needs a usable position on deck before grabbing the ladder.
        bool near = door != null ? route.IsNearDoor(actor,door,approach.WorldPosition) :
            Vector2.DistanceSquared(actor.WorldPosition,approach.WorldPosition) <= route.Shape.Right * route.Shape.Right;
        // Vanilla can consume the final node while the actor is still
        // walking towards it. Let the swing get within physical reach.
        bool settled = near && path.Finished && actor.AnimController.Collider.LinearVelocity.LengthSquared() < 0.01f;
        bool? ready = door is { IsStuck:false, IsJammed:false } && prior == null
            ? null : tool.InPosition(actor,route,settled);
        if (ready == true && (route.BlockedWall?.HasLine(actor) ?? route.BlockedExterior?.HasLine(actor) ??
            actor.CanSeeTarget(door!.Item)) || ready == null && near || settled)
        {
            __result = Vector2.Zero;
            if (door is { IsHorizontal:true } && actor.IsClimbing && actor.AnimController.GetHeightFromFloor() < 1)
            { actor.StopClimbing(); }
            // GoTo otherwise adds manual swimming and avoidance every tick
            // while waiting at a valid end node for the next path refresh.
            if (route.BlockedExterior != null) { __instance.IsPathDirty = false; }
            if (door?.LinkedGap is { } gap && (route.BlockedStack != null
                ? NavigationWorld.Instance.DoorAllowed(door,actor) &&
                    NavigationWorld.CheckDoor(door,actor,approach.CurrentHull?.WorldPosition)
                : NavigationWorld.Usable(gap,0,route.Shape)))
            {
                var waypoint = PathViews.Location(approach.WorldPosition,approach.Submarine,approach.CurrentHull);
                waypoint.ConnectedGap = gap;
                if (__instance.PathFinder.GetSingleNodePenalty(new PathNode(waypoint)).HasValue)
                {
                    ClearArrival(actor,door);
                    RouteInvalidation.Discard(__instance);
                    return false;
                }
            }
            if (Reconsider(__instance,route))
            {
                StuckRecovery.HoldPosition((HumanAIController)actor.AIController);
                return false;
            }
            path.Unreachable = true;
            Navigator.Failures.AddOrUpdate(path,route.BlockedExterior != null ? "[Abandoned] Cannot clear exterior obstacle" :
                $"[Abandoned] Cannot clear obstacle {door?.Item.ID ?? route.BlockedWall?.Barrier.ID}");
            return false;
        }
        if (!path.Finished) { return true; }
        __result = ConvertUnits.ToSimUnits(approach.WorldPosition - actor.WorldPosition);
        return false;
    }
}
