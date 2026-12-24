using System.Reflection;
using System.Reflection.Emit;
using System.Runtime.CompilerServices;
using System.Diagnostics;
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

#if DEBUG
[HarmonyPatch(typeof(PathFinder), "FindPath", typeof(PathNode), typeof(PathNode), typeof(Func<PathNode, bool>), typeof(string), typeof(float), typeof(float))]
internal static class LegacySearch
{
    internal static long Calls;
    static void Prefix() => Calls++;
}
#endif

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
            if (!route.Valid(previous))
            {
                if (route.BlockedDoor is { CanBeTraversed: true } opened)
                { ObstacleSteering.ClearArrival(__instance.character,opened); }
                Discard(__instance);
                previous = null;
            }
            else if (route.HasContinuation && !previous.Unreachable &&
                Vector2.DistanceSquared(target,__instance.currentTargetPos) <= 1 &&
                Navigator.ContinueSearch(__instance,previous,target,minGapSize,startNodeFilter,endNodeFilter,
                    nodeFilter,checkVisibility,outsideNodePenalty))
            {
                return true;
            }
            else if (route.HasContinuation && !previous.Unreachable &&
                (Vector2.DistanceSquared(target,__instance.currentTargetPos) > 1 ||
                 !route.ContinueSegment(previous,__instance.character)))
            {
                // At the last node vanilla always accepts the replacement.
                // Keep the true target and use this tick's filters and origin.
                if (!previous.IsAtEndNode) { __instance.ResetPath(); previous = null; }
                __instance.findPathTimer = -1;
            }
            else
            {
                if (route.HasContinuation && !previous.Unreachable)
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

[HarmonyPatch(typeof(HumanAIController), nameof(HumanAIController.Update))]
internal static class GroundPostureSteering
{
    static void Postfix(HumanAIController __instance)
    {
        if (__instance.SteeringManager is not IndoorsSteeringManager steering ||
            !NavigationSettings.Crew && !NavigationSettings.FollowingMesh(steering) ||
            __instance.Character is not { IsClimbing: false, CurrentHull: Hull hull,
                AnimController: HumanoidAnimController { InWater: false } anim } actor) { return; }
        // Simple physics skips the normal swimming -> standing transition.
        // A tilted collider moves both ladder interaction probes away from
        // the character. Let the native rotation controller right it on land.
        if (anim is { SimplePhysicsEnabled: true, swimming: true, CanWalk: true, OnGround: true } &&
            actor is { IsBot: true, IsPlayer: false, IsRagdolled: false, IsIncapacitated: false, SelectedBy: null } &&
            steering.CurrentPath is { Finished: false, Unreachable: false } active && Navigator.Routes.TryGetValue(active,out _))
        {
            anim.swimming = false;
        }
        // A door node may advance before the back of the collider clears the lintel.
        // Hold the existing crouch across a route refresh until standing fits.
        if (anim.ColliderIndex == 1 && NavigationWorld.Instance.Frozen)
        {
            var standing = AgentShape.ForCharacter(__instance);
            var at = actor.WorldPosition;
            var raised = at + Vector2.UnitY * Math.Max(0,standing.StandingOffset-standing.Crouch.HeightFromFloor);
            if (standing.CanCrouch && NavigationWorld.Instance.Geometry(RegionKey.Room(hull),standing)
                .Blocked(at,raised,standing,NavAction.Walk))
            {
                anim.Crouching = true;
                return;
            }
        }
        if (steering.CurrentPath is not { Unreachable: false } path ||
            !Navigator.Routes.TryGetValue(path, out var route) || !route.NeedsCrouch(path) ||
            path.Finished && Math.Abs(anim.TargetMovement.X) < 0.01f) { return; }
        anim.Crouching = true;
    }
}

[HarmonyPatch(typeof(IndoorsSteeringManager), "GetDiffAndAdvance")]
internal static class LadderExitSteering
{
    private readonly record struct Landing(int NextIndex, float Floor, float Rise);

    // A path refresh can put several ladder nodes at the same height. Native
    // steering can also advance to the first walking node before letting go.
    private static bool TryExit(Character actor, SteeringPath path, out Landing landing)
    {
        landing = default;
        if (path.Unreachable || path.CurrentNode is not { CurrentHull: Hull hull, IsInWater: false } current ||
            actor.Submarine != hull.Submarine || !actor.CanClimb ||
            (current.Ladders ?? path.PrevNode?.Ladders) is not Ladder ladder ||
            actor.SelectedSecondaryItem != ladder.Item || ladder.Item.Submarine != actor.Submarine ||
            !Navigator.Routes.TryGetValue(path,out var route)) { return false; }

        int exitIndex = current.Ladders == null ? path.CurrentIndex - 1 : path.CurrentIndex;
        if (current.Ladders != null)
        {
            // Only group nodes in one landing band. Never skip a hatch or a ladder transfer.
            while (exitIndex + 1 < path.Nodes.Count && path.Nodes[exitIndex + 1].Ladders == ladder)
            {
                var node = path.Nodes[exitIndex + 1];
                if (current.ConnectedGap != null || node.CurrentHull != hull || node.ConnectedGap != null || node.IsInWater ||
                    Math.Abs(node.Position.Y - current.Position.Y) > 2 * Region.WalkBandHalfHeight + 1) { return false; }
                exitIndex++;
            }
        }
        var exit = path.Nodes[exitIndex];
        var next = exitIndex + 1 < path.Nodes.Count ? path.Nodes[exitIndex + 1] : null;
        if (next != null && (next.Ladders != null || next.IsInWater || next.Submarine != actor.Submarine)) { return false; }

        // A hatch node is on the opening plane, not at standing height. Leave
        // interaction to native steering until the hatch is fully traversable.
        float exitY = exit.Position.Y;
        if (exit.ConnectedGap is Gap gap)
        {
            if (gap.IsHorizontal || gap.Open < 1 || gap.ConnectedDoor is { IsFullyOpen: false, IsBroken: false } ||
                exit.Submarine != actor.Submarine || next?.CurrentHull is not Hull upperHull || next.Position.Y <= exitY)
            { return false; }
            hull = upperHull;
            exitY = next.Position.Y;
        }
        else if (exit.CurrentHull != hull || next != null && next.CurrentHull != hull) { return false; }

        var region = NavigationWorld.Instance.Geometry(RegionKey.Room(hull),route.Shape);
        var bottom = ConvertUnits.ToDisplayUnits(actor.AnimController.GetColliderBottom());
        if (region.LadderLanding(bottom.X,exitY) is not float floor || next?.Position.Y < floor) { return false; }
        float rise = floor - bottom.Y;
        landing = new(exitIndex + 1,floor,rise);
        return rise <= 0 || !region.Blocked(actor.WorldPosition,actor.WorldPosition + Vector2.UnitY * rise,
            route.Shape with { Crouches = false });
    }

    // GoTo can finish before steering runs, either releasing a ladder
    // early or counting a fly-by of the landing as a completed order.
    [HarmonyPatch(typeof(AIObjectiveGoTo), nameof(AIObjectiveGoTo.IsCloseEnough), MethodType.Getter)]
    [HarmonyPostfix]
    static void CheckArrival(AIObjectiveGoTo __instance, ref bool __result)
    {
        if (!NavigationSettings.Crew || !__result) { return; }
        // The center of a shallow entrance can be within swimming range
        // while the diver is still outside, even before a path is requested.
        if (__instance.character.CurrentHull == null &&
            __instance.Target is Hull { Submarine: not null } or OrderTarget { Hull: not null })
        { __result = false; return; }
        if (__instance.character is not { AnimController: HumanoidAnimController anim,
                AIController: HumanAIController { SteeringManager: IndoorsSteeringManager { CurrentPath: { } path } } } actor)
        { return; }
        if (actor.IsClimbing)
        {
            if (TryExit(actor,path,out _)) { __result = false; }
            return;
        }
        if (__instance.Target is OrderTarget target && target.Hull != actor.CurrentHull &&
            Navigator.Routes.TryGetValue(path,out var arrival) && path.Nodes.Count > 0 &&
            path.Nodes[^1].CurrentHull == target.Hull &&
            arrival.PendingOrderEntry(actor,path,__instance.IsWaitOrder))
        { __result = false; return; }
        if (!anim.InWater && (!anim.OnGround || anim.Collider.LinearVelocity.Y <= -PlatformDrop.ReleaseSpeed(anim)) &&
            path.CurrentNode is WayPoint current && Navigator.Routes.TryGetValue(path,out var route) &&
            route.ActivePlatformDrop == current) { __result = false; }
    }

    // A bot can fall past the start of a refreshed descent before steering
    // grabs the ladder. At the bottom, aim at the actual exit instead of
    // climbing back to that stale start. Leave the release to normal steering.
    private static void AdvanceToLadderFoot(Character actor, SteeringPath path)
    {
        if (path.CurrentNode is not { Ladders: Ladder ladder, CurrentHull: Hull hull } current ||
            path.Unreachable || actor.AnimController.InWater || actor.CurrentHull != hull || actor.Submarine != hull.Submarine ||
            actor.IsClimbing && actor.SelectedSecondaryItem != ladder.Item ||
            current.Position.Y - actor.Position.Y <= 2 * Region.WalkBandHalfHeight ||
            !Navigator.Routes.TryGetValue(path,out var route)) { return; }

        for (int i = path.CurrentIndex; i + 1 < route.Steps.Length; i++)
        {
            var step = route.Steps[i];
            var node = step.Target;
            if (step.Action != NavAction.Climb || node.Ladders != ladder || node.CurrentHull != hull ||
                node.IsInWater || node.Stairs != null || node.ConnectedGap != null) { return; }
            var next = route.Steps[i + 1];
            if (next.Action != NavAction.Walk) { continue; }
            if (next.Target.CurrentHull == hull && !next.Target.IsInWater &&
                Math.Abs(node.Position.Y - actor.Position.Y) <= 2 * Region.WalkBandHalfHeight &&
                Math.Abs(node.Position.X - actor.Position.X) <= route.Shape.Right - route.Shape.Left)
            { path.SkipToNode(i); }
            return;
        }
    }

    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result)
    {
        if (__instance.character is not { AnimController: HumanoidAnimController anim } actor ||
            __instance.CurrentPath is not { } path) { return true; }
        AdvanceToLadderFoot(actor,path);
        if (!actor.IsClimbing) { return true; }
        if (!TryExit(actor,path,out var landing))
        {
            // A replan can start on a walk node, or end a descent on a solid
            // deck (TryExit only matches platforms). Native steering releases
            // up to half a collider early when the next node is a walk.
            if (path.CurrentNode is not { IsInWater: false, ConnectedGap: null } current ||
                !LadderRecovery.CanRecover(actor) ||
                !Navigator.Routes.TryGetValue(path,out _)) { return true; }
            // Keep direct transfers between aligned ladder sections. A second
            // ladder across the room still requires walking on the deck first.
            if (path.NextNode?.Ladders is Ladder nextLadder &&
                (current.Ladders == null || nextLadder == current.Ladders ||
                 Math.Abs(nextLadder.Item.WorldPosition.X - current.Ladders.Item.WorldPosition.X) <=
                    ConvertUnits.ToDisplayUnits(anim.Collider.GetSize().X))) { return true; }
            if (current.Ladders != null &&
                (current.Ladders.Item != actor.SelectedSecondaryItem || path.NextNode is not { IsInWater: false } ||
                 current.CurrentHull != actor.CurrentHull || current.Position.Y > actor.Position.Y ||
                 actor.Position.Y - current.Position.Y > AgentShape.StandingHeight(anim))) { return true; }
            __result = LadderRecovery.Land(__instance,anim);
            if (!actor.IsClimbing && current.Ladders != null) { path.SkipToNode(path.CurrentIndex + 1); }
            return false;
        }

        __result = landing.Rise < 0 ? -Vector2.UnitY : Vector2.UnitY;
        if (landing.Rise < -Region.WalkBandHalfHeight ||
            landing.Rise > 0 && actor.Position.Y < actor.SelectedSecondaryItem.Rect.Y) { return false; }

        // At a short ladder's top the climbing animation stops applying upward
        // force. Only use the game's step tolerance if it actually finds support.
        anim.IgnorePlatforms = false;
        anim.ForceRefreshFloorY();
        anim.RefreshFloorY(0,ignoreStairs: true);
        if (!anim.OnGround || anim.floorFixture == null ||
            Math.Abs(ConvertUnits.ToDisplayUnits(anim.standOnFloorY) - landing.Floor) > Region.WalkBandHalfHeight)
        {
            anim.IgnorePlatforms = true;
            return false;
        }
        // Clear the previous climb input before native AI blends in the walk.
        // A residual downward request re-enables IgnorePlatforms on release.
        __instance.ResetY();
        actor.StopClimbing();
        path.SkipToNode(landing.NextIndex);
        __result = path.CurrentNode is WayPoint next
            ? ConvertUnits.ToSimUnits(new Vector2(next.WorldPosition.X - actor.WorldPosition.X,0)) : Vector2.Zero;
        return false;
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

        if (current.Stairs != null && route.AdvancePastSwitchback(actor,anim,path))
        {
            // Discard the horizontal input aimed back at the missed tread.
            __instance.ResetX();
            current = path.CurrentNode;
        }
        int index = path.CurrentIndex;
        // Keep steering on the landing until contact. Advancing to a walking
        // node in midair can turn IgnorePlatforms back on over the landing.
        if (InFlight(route,current,anim))
        {
            __result = -Vector2.UnitY;
            return false;
        }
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
        if (diff.Y >= -1 || surface.IsPlatform && Math.Abs(diff.X) > ExitReach(route) ||
            !step.ForcedDrop && ConvertUnits.ToSimUnits(-diff.Y) > anim.ImpactTolerance / 2) { return false; }
        if (!surface.IsPlatform || step.Target.IsInWater) { return true; }
        // OnGround can be true for a frame as the actor passes through a
        // landing. Wait for support to arrest the previous fall first.
        float speed = Math.Max(0, -anim.Collider.LinearVelocity.Y);
        float drift = anim.Collider.LinearVelocity.X * FallTime(-diff.Y);
        return anim.OnGround && Math.Abs(diff.X - ConvertUnits.ToDisplayUnits(drift)) <= ExitReach(route) &&
            speed < PlatformDrop.ReleaseSpeed(anim) &&
            (step.ForcedDrop || PlatformDrop.CanLand(anim, -diff.Y, speed, step.OntoPlatform));
    }

    private static float FallTime(float height) =>
        MathF.Sqrt(2 * ConvertUnits.ToSimUnits(height) / Math.Max(0.01f, -GameMain.World.Gravity.Y));

    // Even after passing the target height, wait for actual support. The
    // previous landing is no longer usable if the actor ends up below it.
    private static bool InFlight(RouteRecord route, WayPoint target, HumanoidAnimController anim) =>
        route.ActivePlatformDrop == target &&
        (!anim.OnGround || anim.Collider.LinearVelocity.Y <= -PlatformDrop.ReleaseSpeed(anim));

    private static bool OnDropSurface(HumanoidAnimController anim, Structure surface) => !surface.Removed &&
        (surface.IsPlatform ? !surface.IsDisabled && anim.floorFixture?.Body.UserData == surface : anim.Stairs == surface);

    [HarmonyPatch(typeof(HumanAIController), nameof(HumanAIController.Update))]
    [HarmonyPostfix]
    static void ApplyPlatformDrop(HumanAIController __instance)
    {
        if (__instance.SteeringManager is not IndoorsSteeringManager { CurrentPath: { Unreachable: false, Finished: false } path } ||
            __instance.Character is not { IsClimbing: false, AnimController: HumanoidAnimController { InWater: false } anim } actor ||
            !Navigator.Routes.TryGetValue(path,out var route) || (uint)path.CurrentIndex >= (uint)route.Steps.Length) { return; }
        var step = route.Steps[path.CurrentIndex];
        // Native AI can turn downward input into a platform release while
        // still approaching the ladder. Keep support until the grab succeeds.
        if (step.Action == NavAction.Climb && step.Target.Ladders != null)
        {
            anim.IgnorePlatforms = false;
            return;
        }
        if (step is { Direction: VerticalDirection.Drop, DropSurface: null } && path.PrevNode is WayPoint previous)
        {
            // Walk down shallow treads. On overlapping vertical platforms,
            // release only after reaching the stack and catch the next floor
            // before accumulating the speed of an uninterrupted free fall.
            var start = previous.WorldPosition;
            var end = step.Target.WorldPosition;
            float speedLimit;
            anim.IgnorePlatforms = false;
            if (start.Y - end.Y > Math.Abs(end.X - start.X))
            {
                float error = Math.Abs(VerticalWalkSteering.HorizontalError(start,end,actor.WorldPosition));
                // This is a supported stack, not a jump to a separate landing.
                // Allow a longer descent between contacts but reserve half the
                // platform probe depth per tick and half the impact tolerance.
                float release = Math.Min(anim.ImpactTolerance * 0.5f,
                    ConvertUnits.ToSimUnits(PlatformDrop.ProbeDepth) / (2 * (float)Timing.Step));
                float fallTime = release / Math.Max(0.01f,-GameMain.World.Gravity.Y) + (float)Timing.Step;
                // Preserve the approach speed while far away, then brake for
                // lateral drift over the next unsupported interval.
                speedLimit = Math.Min(anim.GetCurrentSpeed(true), ConvertUnits.ToSimUnits(error) / Math.Max(fallTime,0.1f));
                anim.IgnorePlatforms = error <= ExitReach(route) &&
                    anim.Collider.LinearVelocity.Y > -release;
            }
            else { speedLimit = anim.GetCurrentSpeed(false); }
            var movement = anim.TargetMovement;
            movement.X = Math.Clamp(movement.X, -speedLimit, speedLimit);
            anim.TargetMovement = movement;
            return;
        }
        if (step.DropSurface is not { IsPlatform: true } platform) { return; }
        if (InFlight(route,step.Target,anim))
        {
            // Restore collisions as soon as the feet clear the source.
            anim.IgnorePlatforms = anim.GetColliderBottom().Y >=
                ConvertUnits.ToSimUnits(platform.Rect.Y - PlatformDrop.ProbeDepth);
            return;
        }
        var diff = step.Target.WorldPosition - actor.WorldPosition;
        if (diff.Y < -1 && !step.Target.IsInWater && OnDropSurface(anim,platform))
        {
            // Horizontal velocity persists in free fall. Brake on the source
            // until the projected landing is within reach of the waypoint.
            var movement = anim.TargetMovement;
            float limit = ConvertUnits.ToSimUnits(Math.Abs(diff.X)) / FallTime(-diff.Y);
            movement.X = Math.Clamp(movement.X, -limit, limit);
            anim.TargetMovement = movement;
        }
        anim.IgnorePlatforms = CanDrop(route,path.CurrentIndex,actor,anim,out _);
        route.ActivePlatformDrop = anim.IgnorePlatforms ? step.Target : null;
    }

    private static float ExitReach(RouteRecord route) => Math.Max(16,(route.Shape.Right - route.Shape.Left) / 2f);
}

[HarmonyPatch(typeof(IndoorsSteeringManager), "GetDiffAndAdvance")]
internal static class DoorArrival
{
    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result)
    {
        if (__instance.CurrentPath is not { Unreachable: false, Finished: false } path ||
            !Navigator.Routes.TryGetValue(path,out var route)) { return true; }
        if (__instance.character is { AIController: HumanAIController ai } actor)
        {
            var world = NavigationWorld.Instance;
            var node = path.CurrentNode?.ConnectedDoor is { CanBeTraversed: false }
                ? path.CurrentNode : path.NextNode;
            if (node?.ConnectedDoor is { CanBeTraversed: false } door &&
                route.IsNearDoor(actor,door,node.WorldPosition))
            {
                if (!world.WaitForDoor(actor,door))
                {
                    RouteInvalidation.Discard(__instance);
                    __result = Vector2.Zero;
                    return false;
                }
                // Keep the original steering and button logic running. A sensor
                // can require a closer approach or a limb moving on the ladder.
                StuckRecovery.HoldPosition(ai);
                if (float.IsPositiveInfinity(__instance.checkDoorsTimer)) { __instance.checkDoorsTimer = 0.3f; }
            }
            else { world.StopWaiting(actor); }
        }
        // Other leaves on the same button can have a longer opening animation.
        if (!route.WaitingForStack(path.CurrentNode) && !route.WaitingForStack(path.NextNode)) { return true; }
        __result = Vector2.Zero;
        return false;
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
            __instance.character?.AIController is not HumanAIController ||
            !Navigator.Routes.TryGetValue(path,out _)) { return; }
        // A negative button check says nothing about proximity sensors or
        // external controls. DoorArrival owns the timeout even while stationary.
        if (path.NextNode?.ConnectedDoor != null || path.CurrentNode?.ConnectedDoor != null)
        { path.Unreachable = false; }
    }
}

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
        if (!NavigationSettings.ClearObstacles || GameMain.NetworkMember is { IsClient: true } ||
            !actor.IsBot || actor.Removed || actor.IsDead || !actor.CanInteract || actor.IsClimbing ||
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

[HarmonyPatch(typeof(IndoorsSteeringManager), "GetDiffAndAdvance")]
internal static class VerticalWalkSteering
{
    // The ends can be on opposite edges of a platform stack. Track the
    // segment just ahead of our height, not the edge at the final landing.
    private const float LookAhead = 32;

    internal static float HorizontalError(Vector2 start, Vector2 end, Vector2 position)
    {
        float rise = end.Y - start.Y;
        float progress = Math.Clamp((position.Y + Math.Sign(rise) * LookAhead - start.Y) / rise, 0, 1);
        return MathHelper.Lerp(start.X, end.X, progress) - position.X;
    }

    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result)
    {
        if (__instance.character is not { AnimController: HumanoidAnimController { CanWalk: true } anim, IsClimbing: false } actor ||
            __instance.CurrentPath is not { Unreachable: false, Finished: false } path ||
            !Navigator.Routes.TryGetValue(path, out var route)) { return true; }
        if (path.IsAtEndNode && actor.CurrentHull != path.CurrentNode.CurrentHull &&
            actor.AIController is HumanAIController ai &&
            ai.ObjectiveManager.GetActiveObjective() is AIObjectiveGoTo { Target: OrderTarget target } order &&
            target.Hull == path.CurrentNode.CurrentHull &&
            route.PendingOrderEntry(actor,path,order.IsWaitOrder))
        {
            __result = ConvertUnits.ToSimUnits(path.CurrentNode.WorldPosition - actor.WorldPosition);
            return false;
        }
        if (anim.InWater) { return true; }
        while (path.CurrentIndex < route.Steps.Length && path.PrevNode is WayPoint previous)
        {
            var step = route.Steps[path.CurrentIndex];
            // Floor contact lifts the collider only after it crosses the
            // lip. Aiming up at that corner kills horizontal movement.
            if (step.StepDirection != 0 && actor.CurrentHull == step.Target.CurrentHull &&
                Math.Abs(step.Target.Position.X-actor.Position.X) <= 2 * LookAhead &&
                Math.Abs(step.Target.Position.Y-actor.Position.Y) <= Region.MaxFloorStep + Region.WalkBandHalfHeight)
            {
                // Hold the corner while the collider settles. Otherwise a new
                // search can start inside the expanded edge of the upper deck.
                float ahead = (step.Target.Position.X-actor.Position.X) * step.StepDirection;
                if (ahead > 0 || ahead > -LookAhead && step.Target.Position.Y-actor.Position.Y > Region.WalkBandHalfHeight &&
                    (route.Steps[path.CurrentIndex+1].Target.Position.X-actor.Position.X)*step.StepDirection > 0)
                {
                    __instance.ResetY();
                    __result = Vector2.UnitX * step.StepDirection;
                    return false;
                }
                path.SkipToNextNode();
                continue;
            }
            bool descending = step is { Direction: VerticalDirection.Drop, DropSurface: null };
            if (!descending && step.Action != NavAction.Ascend) { break; }
            var start = previous.WorldPosition;
            var end = step.Target.WorldPosition;
            if (descending && start.Y - end.Y <= Math.Abs(end.X - start.X)) { break; }
            Vector2 diff = end - actor.WorldPosition;
            bool atHeight = descending ? diff.Y >= -8 : diff.Y <= 8;
            // A short rise into the walking band can also occur on solid decking
            // at a ladder foot. Steering straight up there never reaches the ladder.
            if (!atHeight && !descending && diff.Y <= LookAhead && anim.OnGround &&
                anim.floorFixture?.Body.UserData is Structure { StairDirection: Direction.None } &&
                actor.Submarine == step.Target.Submarine)
            {
                float standingY = ConvertUnits.ToDisplayUnits(anim.standOnFloorY) + route.Shape.WalkOffset;
                atHeight = Math.Abs(step.Target.Position.Y - standingY) <= Region.WalkBandHalfHeight + 1;
            }
            if (atHeight && Math.Abs(diff.X) <= 12)
            {
                path.SkipToNextNode();
                continue;
            }
            float vertical = descending ? -LookAhead : LookAhead;
            if (!atHeight)
            {
                diff.X = HorizontalError(start,end,actor.WorldPosition);
                __instance.ResetX();
            }
            __result = ConvertUnits.ToSimUnits(new Vector2(Math.Clamp(diff.X, -24, 24), atHeight ? 0 : vertical));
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
        if (NavigationSettings.Core) { NavigationWorld.Instance.RebuildPending(); }
    }
}

[HarmonyPatch(typeof(GameScreen), nameof(GameScreen.Update))]
internal static class SimulationTime
{
    private static readonly TimingSamples samples = new();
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
    internal static double P95 => samples.P95;
    internal static void Clear() { samples.Clear(); Peak = NavigationPeak = 0; Ticks = OverBudget = NavigationOverBudget = 0; }
    [HarmonyPriority(Priority.First)]
    static void Prefix(out long __state)
    {
        VesselNavigation.BindThread();
        NavMeshQuery.BeginFrame();
        tickStart = __state = Stopwatch.GetTimestamp();
        navigationTicks = 0;
    }
    [HarmonyPriority(Priority.Last)]
    static void Postfix(long __state)
    {
        NavMeshQuery.EndFrame();
        double ms = Stopwatch.GetElapsedTime(__state).TotalMilliseconds;
        samples.Add(ms);
        Ticks++;
        if (ms > 16) { OverBudget++; }
        Peak = Math.Max(Peak, ms);
        double navMs = navigationTicks * 1000.0 / Stopwatch.Frequency;
        NavigationPeak = Math.Max(NavigationPeak, navMs);
        if (navMs > 16) { NavigationOverBudget++; }
        NavigationMetrics.EndTick();
        tickStart = 0;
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
    private const int QueryLimit = 4;
    private readonly record struct Waiter(IndoorsSteeringManager Manager, AIObjective Task, long Tick);
    private static readonly List<Waiter> waiting = new();
    private static IndoorsSteeringManager? reserved;
    private static double frame;
    private static long initialQueries;

    internal static void Clear()
    {
        waiting.Clear();
        reserved = null;
        frame = double.NaN;
        initialQueries = 0;
    }

    private static AIObjective? Emergency(IndoorsSteeringManager manager) =>
        manager.character is { Removed: false, IsDead: false, AIController: HumanAIController ai } &&
        ai.PathSteering == manager && ai.ObjectiveManager.CurrentObjective is
            { Abandon: false, Priority: >= AIObjectiveManager.EmergencyObjectivePriority } task ? task : null;

    private static void BeginFrame()
    {
        if (frame == Timing.TotalTime) { return; }
        frame = Timing.TotalTime;
        initialQueries = Navigator.Queries;
        // Preserve arrival order only while the same emergency keeps retrying.
        for (int i = waiting.Count - 1; i >= 0; i--)
        {
            var w = waiting[i];
            if (w.Tick != SimulationTime.Ticks - 1 || Emergency(w.Manager) != w.Task ||
                w.Manager.CurrentPath is { Finished: false, Unreachable: false })
            { waiting.RemoveAt(i); }
        }
        reserved = waiting.Count > 0 ? waiting[0].Manager : null;
    }

    internal static bool Available => CanSeek(null);

    // Only steering without a usable path may claim the fourth slot.
    // All callers, including the oldest waiter, still obey both time limits.
    internal static bool CanSeek(IndoorsSteeringManager? request)
    {
        BeginFrame();
        int limit = reserved == null || request == reserved ? QueryLimit : QueryLimit - 1;
        bool full = Navigator.Queries - initialQueries >= limit;
        if (!full && SimulationTime.HasTime) { return true; }
        if (request != null && (full || waiting.Count > 0) && Emergency(request) is { } task)
        {
            var entry = new Waiter(request, task, SimulationTime.Ticks);
            for (int i = 0; i < waiting.Count; i++)
            {
                if (waiting[i].Manager != request) { continue; }
                waiting[i] = entry;
                return false;
            }
            if (full) { waiting.Add(entry); }
        }
        return false;
    }

    // Release only after retry throttling, just before vanilla requests the path.
    internal static void Serving(IndoorsSteeringManager manager)
    {
        if (reserved == manager) { reserved = null; }
        for (int i = 0; i < waiting.Count; i++)
        {
            if (waiting[i].Manager == manager) { waiting.RemoveAt(i); return; }
        }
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
        if (!NavigationSettings.Crew) { return WayPoint.WayPointList; }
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
        if (!NavigationSettings.Core || spawnType != SpawnType.Path || assignedJob != null || !string.IsNullOrEmpty(spawnPointTag)) { return true; }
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
