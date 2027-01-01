using System.Runtime.CompilerServices;
using Barotrauma;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// CrewManager resets the previous controller before handing it back to AI.
// The order survives, but its path may still start on the player's old deck.
[HarmonyPatch(typeof(HumanAIController), nameof(HumanAIController.Reset))]
internal static class CrewRouteReset
{
    static void Postfix(HumanAIController __instance)
    {
        if (NavigationSettings.Core && __instance.Character is { IsOnPlayerTeam: true } &&
            __instance.PathSteering is { } manager)
        { RouteInvalidation.ResetForControlChange(manager); }
    }
}

[HarmonyPatch(typeof(IndoorsSteeringManager), nameof(IndoorsSteeringManager.ResetPath))]
internal static class PathReset
{
    // Observe only a real loss of a complete mesh route. Never suppress a
    // reset or retain the path a safety check just rejected.
    static void Prefix(IndoorsSteeringManager __instance)
    {
        if (__instance.CurrentPath is { } path) { RouteInvalidation.NoteReset(__instance,path); }
    }
}

[HarmonyPatch(typeof(IndoorsSteeringManager), "CalculateSteeringSeek")]
internal static class RouteInvalidation
{
    // Only the movement call can consume a partial path. Task feasibility
    // checks and nested queries from callbacks must receive complete paths.
    [ThreadStatic] private static IndoorsSteeringManager? seeking;

    internal static bool TakeSteeringQuery(PathFinder finder, Vector2 start, Vector2 end, SteeringPath? current)
    {
        if (seeking is not { } manager || manager.PathFinder != finder || manager.CurrentPath != current ||
            manager.currentTargetPos != end || manager.character.SimPosition != start) { return false; }
        seeking = null;
        return true;
    }

    static void Finalizer(IndoorsSteeringManager? __state) => seeking = __state;

    static void Postfix(IndoorsSteeringManager __instance)
    {
        // An inlined ResetPath cannot tell us what it cleared. Never carry a
        // throttle across a failed search, foreign route or partial handoff.
        if (retries.TryGetValue(__instance,out var retry) && retry.State == RetryState.Idle &&
            !CompleteRoute(__instance.CurrentPath))
        { retries.Remove(__instance); }
        // Native steering can advance several nodes in one update. Keep a
        // handoff visible as pending until the next budgeted seek replaces it.
        if (__instance.CurrentPath is { Finished: true, Unreachable: false } path &&
            Navigator.Routes.TryGetValue(path,out var route) && route.HasContinuation)
        {
            path.SkipToNode(path.Nodes.Count - 1);
            __instance.findPathTimer = -1;
        }
    }

    private readonly record struct ResetRequest(AIObjective Task, AIObjective Active, Submarine? Host,
        float Width, float Outside, bool Visible, Delegate? Start, Delegate? End, Delegate? Filter,
        Delegate? Edge, Delegate? Node, int Revision, long Breaches);

    private enum RetryState { Idle, Invalidated, Reset, DelayedReset }

    private sealed class Retry
    {
        private Hull? room;
        private Vector2 origin, target;
        private ResetRequest? last;
        internal double Next;
        internal RetryState State;

        internal bool Delay(IndoorsSteeringManager manager, Vector2 goal, float width, float outside, bool visible,
            Delegate? start, Delegate? end, Delegate? filter)
        {
            var actor = manager.character;
            ResetRequest? request = null;
            if (State != RetryState.Invalidated)
            {
                // External resets still obey vanilla's timer. Only a second
                // immediate seek for the same non-urgent task can be delayed.
                if (actor.IsClimbing || actor.AIController is not HumanAIController ai ||
                    ai.ObjectiveManager.CurrentObjective is not { Abandon: false, Priority: < AIObjectiveManager.EmergencyObjectivePriority } task ||
                    ai.ObjectiveManager.GetActiveObjective() is not { Abandon: false } active)
                { retries.Remove(manager); return false; }
                var finder = manager.PathFinder;
                var world = NavigationWorld.Instance;
                request = new(task,active,actor.Submarine,width,outside,visible,start,end,filter,
                    finder.GetNodePenalty,finder.GetSingleNodePenalty,world.QueryRevision,world.BreachRevision);
            }
            if (Timing.TotalTime < Next && last == request && room == actor.CurrentHull &&
                Vector2.DistanceSquared(actor.Position,origin) < 50 * 50 &&
                Vector2.DistanceSquared(goal,target) < 0.04f * 0.04f)
            {
                if (State == RetryState.Reset)
                { NavigationMetrics.DelayedResets++; State = RetryState.DelayedReset; }
                return true;
            }
            room = actor.CurrentHull;
            origin = actor.Position;
            target = goal;
            last = request;
            Next = Timing.TotalTime + 0.25;
            State = RetryState.Idle;
            return false;
        }
    }

    private static readonly ConditionalWeakTable<IndoorsSteeringManager, Retry> retries = new();

    internal static void Clear()
    {
        retries.Clear();
        CreatureRetry.Clear();
    }

    private static bool CompleteRoute(SteeringPath? path) =>
        path is { Finished: false, Unreachable: false } &&
        Navigator.Routes.TryGetValue(path,out var route) && !route.HasContinuation && !route.IsApproach;

    internal static void NoteReset(IndoorsSteeringManager manager, SteeringPath path)
    {
        if (manager.character?.AIController is not HumanAIController) { return; }
        if (!CompleteRoute(path)) { retries.Remove(manager); return; }
        retries.GetOrCreateValue(manager).State = RetryState.Reset;
    }

    internal static void ResetForControlChange(IndoorsSteeringManager manager)
    {
        if (manager.CurrentPath is { } path && !Navigator.Routes.TryGetValue(path,out _) &&
            !Navigator.Failures.TryGetValue(path,out _)) { retries.Remove(manager); return; }
        manager.ResetPath();
        retries.Remove(manager);
        manager.findPathTimer = -1;
    }

    internal static void Discard(IndoorsSteeringManager manager)
    {
        Navigator.Invalidated(manager.PathFinder);
        manager.ResetPath();
        manager.findPathTimer = -1;
        retries.GetOrCreateValue(manager).State = RetryState.Invalidated;
    }

    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result, Vector2 target, float minGapSize,
        Func<PathNode,bool>? startNodeFilter, Func<PathNode,bool>? endNodeFilter, Func<PathNode,bool>? nodeFilter,
        bool checkVisibility, float outsideNodePenalty, out IndoorsSteeringManager? __state)
    {
        __state = seeking;
        seeking = null;
        if (!NavigationSettings.UseMesh(__instance.character)) { return true; }
        var previous = __instance.CurrentPath;
        if (previous != null && Navigator.Routes.TryGetValue(previous,out var route))
        {
            bool valid = route.Valid(previous);
            bool continuing = valid && route.HasContinuation && !previous.Unreachable;
            float targetDeltaSquared = continuing ? Vector2.DistanceSquared(target, __instance.currentTargetPos) : 0;
            if (!valid)
            {
                if (route.BlockedDoor is { CanBeTraversed: true } opened)
                { ObstacleSteering.ClearArrival(__instance.character,opened); }
                Discard(__instance);
                previous = null;
            }
            else if (continuing && targetDeltaSquared <= 1 &&
                Navigator.ContinueSearch(__instance,previous,target,minGapSize,startNodeFilter,endNodeFilter,
                    nodeFilter,checkVisibility,outsideNodePenalty))
            {
                return true;
            }
            else if (continuing && (targetDeltaSquared > 1 || !route.ContinueSegment(previous, __instance.character)))
            {
                // At the last node vanilla always accepts the replacement.
                // Keep the true target and use this tick's filters and origin.
                if (!previous.IsAtEndNode) { __instance.ResetPath(); previous = null; }
                __instance.findPathTimer = -1;
            }
            else
            {
                if (continuing)
                { __instance.findPathTimer = Math.Max(__instance.findPathTimer,0); }
                if (NavigationSettings.Environment && !route.IsApproach)
                {
                    EnvironmentReview.TryImprove(__instance,previous,target,minGapSize,startNodeFilter,endNodeFilter,nodeFilter,
                        checkVisibility,outsideNodePenalty,route);
                    previous = __instance.CurrentPath;
                }
            }
        }
        // A new objective can inherit the old search cooldown halfway up a ladder.
        // Request its route now, still respecting the frame budget and retry delay.
        if (previous == null && LadderRecovery.CanRecover(__instance.character))
        {
            __instance.Reset();
            __instance.findPathTimer = -1;
        }
        bool needsPath = previous == null || previous.Finished || previous.Unreachable;
        if (needsPath && __instance.character?.AIController is EnemyAIController &&
            endNodeFilter == null && nodeFilter == null &&
            CreatureRetry.Waiting(__instance,target,minGapSize,outsideNodePenalty,checkVisibility,startNodeFilter))
        { __result = Vector2.Zero; return false; }
        bool due = needsPath && __instance.findPathTimer < 0;
        if (!FrameBudget.CanSeek(due ? __instance : null) && __instance.findPathTimer <= 0)
        {
            if (needsPath) { __result = Vector2.Zero; return false; }
            __instance.findPathTimer = (float)Timing.Step;
        }
        // Discard an unsafe path immediately. If its replacement also fails
        // validation before the actor moves, don't repeat the same search
        // every tick. Keep the deadline fixed so retries cannot starve.
        retries.TryGetValue(__instance,out var retry);
        // ResetPath is small enough to have been inlined before Harmony loaded.
        // Its dirty flag survives that case. Seed the same request window only
        // on an actual due, empty seek. A first request always runs immediately.
        if (previous == null && due && __instance.IsPathDirty &&
            (retry == null || retry.State == RetryState.Idle) &&
            __instance.character?.AIController is HumanAIController)
        {
            retry ??= retries.GetOrCreateValue(__instance);
            retry.State = RetryState.Reset;
        }
        if (retry != null)
        {
            if (previous != null && (retry.State != RetryState.Idle || Timing.TotalTime >= retry.Next))
            { retries.Remove(__instance); }
            else if (previous == null && due && retry.State != RetryState.Idle &&
                retry.Delay(__instance,target,minGapSize,outsideNodePenalty,checkVisibility,startNodeFilter,endNodeFilter,nodeFilter))
            { __result = Vector2.Zero; return false; }
        }
        if (due) { FrameBudget.Serving(__instance); }
        // Never let a periodic cost comparison pit a short leg against an
        // existing complete route. Only segment mandatory replacements.
        if (__instance.character?.AIController != null && __instance.findPathTimer < 0 &&
            (previous == null || previous.Unreachable || previous.Finished || previous.IsAtEndNode ||
             __instance.character.Params.PathFinderPriority > 0.5f && Vector2.DistanceSquared(target,__instance.currentTargetPos) > 1))
        { seeking = __instance; }
        return true;
    }
}
