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
        // Native steering can advance several nodes in one update. Keep a
        // handoff visible as pending until the next budgeted seek replaces it.
        if (__instance.CurrentPath is { Finished: true, Unreachable: false } path &&
            Navigator.Routes.TryGetValue(path,out var route) && route.HasContinuation)
        {
            path.SkipToNode(path.Nodes.Count - 1);
            __instance.findPathTimer = -1;
        }
    }

    private sealed class Retry
    {
        internal Hull? Room;
        internal Vector2 Origin, Target;
        internal double Next;
        internal bool Pending;
    }

    private static readonly ConditionalWeakTable<IndoorsSteeringManager, Retry> retries = new();

    internal static void ResetForControlChange(IndoorsSteeringManager manager)
    {
        retries.Remove(manager);
        if (manager.CurrentPath is { } path && !Navigator.Routes.TryGetValue(path,out _) &&
            !Navigator.Failures.TryGetValue(path,out _)) { return; }
        manager.ResetPath();
        manager.findPathTimer = -1;
    }

    internal static void Discard(IndoorsSteeringManager manager)
    {
        Navigator.Invalidated(manager.PathFinder);
        manager.ResetPath();
        manager.findPathTimer = -1;
        retries.GetOrCreateValue(manager).Pending = true;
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
        bool due = needsPath && __instance.findPathTimer < 0;
        if (!FrameBudget.CanSeek(due ? __instance : null) && __instance.findPathTimer <= 0)
        {
            if (needsPath) { __result = Vector2.Zero; return false; }
            __instance.findPathTimer = (float)Timing.Step;
        }
        // Discard an unsafe path immediately. If its replacement also fails
        // validation before the actor moves, don't repeat the same search
        // every tick. Keep the deadline fixed so retries cannot starve.
        if (previous == null && __instance.findPathTimer < 0 &&
            retries.TryGetValue(__instance,out var retry) && retry.Pending)
        {
            var actor = __instance.character;
            var room = actor.CurrentHull;
            // A swimmer has no room. Keep the steering query marker below
            // so an on-site replan can still return an ice approach.
            if (Timing.TotalTime < retry.Next && retry.Room == room &&
                Vector2.DistanceSquared(actor.Position,retry.Origin) < 50 * 50 &&
                Vector2.DistanceSquared(target,retry.Target) < 0.04f * 0.04f)
            { __result = Vector2.Zero; return false; }
            retry.Room = room;
            retry.Origin = actor.Position;
            retry.Target = target;
            retry.Next = Timing.TotalTime + 0.25;
            retry.Pending = false;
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
