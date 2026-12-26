using System.Reflection;
using System.Reflection.Emit;
using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Items.Components;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// SteerThroughGap resets the path and aims at the room receiving water.
// At a hatch this can steer a diver into the plating beside the opening.
// Keep a route through doors and permanent exterior openings even when
// there is no door item. Preserve the shortcut for damaged walls.
[HarmonyPatch(typeof(AIObjectiveGoTo), "SeekGaps")]
internal static class ExteriorDoorApproach
{
    static void Postfix(AIObjectiveGoTo __instance)
    {
        if (NavigationSettings.Crew && __instance.UsePathingOutside &&
            __instance.TargetGap is { ConnectedDoor: not null } or { IsRoomToRoom: false, ConnectedWall: null } &&
            __instance.character is { CurrentHull: null, AIController: HumanAIController ai } &&
            ai.SteeringManager == ai.PathSteering)
        { __instance.TargetGap = null; }
    }
}

// After a return the safety objective can immediately call idle Wander.
// In a flooded vestibule it can swim straight back through the open hatch.
// Only remove outward drift from wandering, never from a directed move.
[HarmonyPatch(typeof(AIObjectiveIdle), nameof(AIObjectiveIdle.Wander))]
internal static class IdleHatchSteering
{
    static void Postfix(AIObjectiveIdle __instance)
    {
        if (!NavigationSettings.Crew || __instance.character is not
            { CurrentHull: Hull room, AnimController.InWater: true, AIController: HumanAIController ai } actor ||
            room.Rect.Height >= FarseerPhysics.ConvertUnits.ToDisplayUnits(ai.ColliderLength)) { return; }
        foreach (var gap in room.ConnectedGaps)
        {
            if (gap.IsHorizontal || gap.IsRoomToRoom || gap.ConnectedDoor is not { CanBeTraversed: true } ||
                Math.Abs(actor.WorldPosition.X - gap.WorldPosition.X) > gap.Rect.Width * 0.5f) { continue; }
            if ((gap.WorldPosition.Y - room.WorldPosition.Y) * ai.PathSteering.steering.Y > 0)
            { ai.PathSteering.ResetY(); }
        }
    }
}

// Decide at the point where vanilla builds its node filter and reviews the
// current path. Never persist a permission on a moving target or a repeat order.
[HarmonyPatch(typeof(AIObjectiveGoTo), "Act")]
internal static class ExteriorTaskRoutes
{
    static void Prefix(AIObjectiveGoTo __instance)
    {
        if (!NavigationSettings.Crew) { return; }
        if (__instance.SourceObjective is AIObjectiveFixLeak repair && repair.gotoObjective == __instance)
        { LeakRepairProgress.ApproachFloor(__instance, repair.Leak); }

        // HumanAIController takes the speed from the root order. Honor
        // walking on a short repair approach only while that leg is active.
        if (__instance is { ForceWalkPermanently: true, Target: OrderTarget,
                SourceObjective: AIObjectiveOperateItem { OperateTarget: Gap } } &&
            __instance.objectiveManager.CurrentObjective is AIObjectiveFixLeaks order)
        {
            order.ForceWalkTemporarily = true;
        }

        // HasOutdoorsNodes includes the part already swum. On re-entry or
        // when a follow target comes aboard, replan indoors before vanilla
        // mistakes the previous route for a forbidden departure and abandons.
        if (__instance.character is { CurrentHull: not null, AIController: HumanAIController ai } &&
            ai.PathSteering?.CurrentPath?.HasOutdoorsNodes == true && !RequiresExterior(__instance))
        {
            RouteInvalidation.Discard(ai.PathSteering);
        }

        // Outside steering uses SelectedAiTarget to notice a nearby boat.
        // A position order has no entity to select, so a swimmer can keep
        // circling an open hatch without ever requesting an entry route.
        if (__instance is { UsePathingOutside: true, Target: OrderTarget { Hull.Removed: false } or Hull { Removed: false } } &&
            __instance.character is { Submarine: null, AnimController.InWater: true, AIController: HumanAIController swimmer } &&
            swimmer.SteeringManager != swimmer.PathSteering && RequiresExterior(__instance) &&
            Vector2.DistanceSquared(swimmer.Character.WorldPosition,__instance.Target.WorldPosition) <
                swimmer.minSteeringBuffer * swimmer.minSteeringBuffer)
        {
            swimmer.PathSteering.Reset();
            swimmer.PathSteering.ResetPath();
            swimmer.steeringManager = swimmer.PathSteering;
        }
    }

    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions) =>
        instructions.MethodReplacer(AccessTools.PropertyGetter(typeof(AIObjectiveGoTo), nameof(AIObjectiveGoTo.AllowGoingOutside)),
            AccessTools.DeclaredMethod(typeof(ExteriorTaskRoutes), nameof(RequiresExterior)));

    internal static bool RequiresExterior(AIObjectiveGoTo move)
    {
        if (!NavigationSettings.Crew) { return move.AllowGoingOutside; }
        var target = move.Target;
        if (target is null or Entity { Removed: true } || target == move.character) { return false; }

        var source = move.character.CurrentHull?.Submarine;
        if (source == null && target is Hull)
        {
            // An actor already in the water must be able to re-enter a room.
            return true;
        }

        // Native exploration, return and follow orders opt in themselves.
        // Only direct movement orders and the actual rescue leg may opt in
        // implicitly. Fetching supplies for a rescue is still an indoor task.
        bool mayLeave = move.AllowGoingOutside || move.objectiveManager.IsOrder(move) ||
            target is Character { IsDead: false } patient &&
            move.objectiveManager.GetFirstActiveObjective<AIObjectiveRescue>() is { } rescue &&
            rescue.Target == patient && rescue.goToObjective == move;
        if (!mayLeave || source == null) { return mayLeave; }

        // A path point can be attached to a vessel for movement while lying in open water.
        if (move.AllowGoingOutside && target is WayPoint { CurrentHull: null, ConnectedGap: null } point &&
            Hull.FindHull(point.WorldPosition) == null) { return true; }

        // A wall, leak or hatch may be centered outside its room.
        var destination = target.Submarine ?? Hull.FindHull(target.WorldPosition)?.Submarine;
        return destination == null || !DockingRoute.CanTraverse(source, destination, move.character);
    }
}

// FixLeak retries a nearby failed approach indefinitely. Before the native
// callback removes that approach, queue a normal descent to the deck so the
// next attempt can start off the ladder or swim up once the room floods.
[HarmonyPatch]
internal static class LadderRepairRecovery
{
    internal sealed class Retry
    {
        internal double After;
        internal bool Active(double now, bool climbing, bool wet, bool operating)
        {
            if (now >= After || wet || !climbing || operating) After = 0;
            return After > now;
        }
    }
    private static readonly ConditionalWeakTable<AIObjectiveFixLeak, Retry> retries = new();

    [HarmonyPrefix, HarmonyPatch(typeof(AIObjectiveGoTo), "OnAbandon")]
    static void Descend(AIObjectiveGoTo __instance)
    {
        if (!NavigationSettings.Crew || __instance.SourceObjective is not AIObjectiveFixLeak repair ||
            repair.gotoObjective != __instance || repair.Leak is not { Removed: false, Open: > 0 } leak ||
            __instance.character is not { AnimController.InWater: false,
                CurrentHull: { } room, AIController: HumanAIController ai } actor ||
            !leak.linkedTo.Contains(room) || ai.PathSteering?.CurrentPath is not { Unreachable: true } path ||
            !Navigator.Failures.TryGetValue(path, out _)) { return; }

        retries.Remove(repair);
        if (!actor.IsClimbing || WeldingPosition.DeckBelow(leak,room,AgentShape.ForCharacter(ai)) is not { } deck ||
            Vector2.DistanceSquared(deck.Point,actor.WorldPosition) <= 50 * 50) { return; }

        retries.GetOrCreateValue(repair).After = Timing.TotalTimeUnpaused + 10;
        double deadline = Timing.TotalTimeUnpaused + 6;
        repair.AddSubObjective(new AIObjectiveGoTo(new OrderTarget(deck.Point,room),actor,ai.ObjectiveManager)
        {
            SpeakIfFails = false,
            requiredCondition = () => actor.CurrentHull == room && !actor.IsClimbing,
            AbortCondition = _ => leak.Removed || leak.Open <= 0 || room.Removed ||
                actor.AnimController.InWater || Timing.TotalTimeUnpaused > deadline
        }, allowMultipleInstances: true);
    }

    // Allow another repair to run without putting this leak on the order's
    // ignore list. If this is the only leak, the retry stays active.
    [HarmonyPostfix, HarmonyPatch(typeof(AIObjectiveFixLeak), "GetPriority")]
    static void YieldToOtherLeaks(AIObjectiveFixLeak __instance, ref float __result)
    {
        if (!NavigationSettings.Crew || !retries.TryGetValue(__instance,out var retry)) { return; }
        var actor = __instance.character;
        if (!retry.Active(Timing.TotalTimeUnpaused,
            actor.IsClimbing,actor.AnimController.InWater,__instance.operateObjective != null))
        { retries.Remove(__instance); return; }
        if (Gap.GapList.Any(g => g != __instance.Leak && !g.Removed && g.Open > 0 &&
            g.ConnectedWall != null && g.Submarine == actor.Submarine && !g.IsRoomToRoom))
        { __instance.Priority = __result = 0; }
    }
}

// Priority is checked before Act. Preserve every parent task's own rule.
[HarmonyPatch(typeof(AIObjective), nameof(AIObjective.IsAllowed), MethodType.Getter)]
internal static class ExteriorTaskPriority
{
    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions) =>
        instructions.MethodReplacer(AccessTools.PropertyGetter(typeof(AIObjective), nameof(AIObjective.AllowOutsideSubmarine)),
            AccessTools.DeclaredMethod(typeof(ExteriorTaskPriority), nameof(CanContinue)));

    private static bool CanContinue(AIObjective objective) =>
        objective.AllowOutsideSubmarine || NavigationSettings.Crew && objective is AIObjectiveGoTo move && ExteriorTaskRoutes.RequiresExterior(move);
}

// Filter only the job's automatic target selection. The command UI uses
// the same prefab lookup to decide whether to show a target picker.
[HarmonyPatch(typeof(AIObjectiveManager), nameof(AIObjectiveManager.CreateAutonomousObjectives))]
internal static class ReactorOrderTargets
{
    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions) =>
        instructions.MethodReplacer(AccessTools.Method(typeof(OrderPrefab), nameof(OrderPrefab.GetMatchingItems),
            [typeof(Submarine), typeof(bool), typeof(CharacterTeamType?), typeof(Character), typeof(Identifier)]),
            AccessTools.DeclaredMethod(typeof(ReactorOrderTargets), nameof(AutomaticTargets)));

    private static List<Item> AutomaticTargets(OrderPrefab prefab, Submarine submarine, bool playerSubOrOutpost,
        CharacterTeamType? team, Character actor, Identifier option)
    {
        var items = prefab.GetMatchingItems(submarine, playerSubOrOutpost, team, actor, option);
        if (!NavigationSettings.Crew || prefab.Identifier != "operatereactor" || items.Count < 2) { return items; }
        for (int i = items.Count - 1; i >= 0; i--)
        {
            var item = items[i];
            if (!item.Prefab.RequireBodyInsideTrigger || item.Prefab.Triggers.Length == 0 ||
                item.GetComponent<Reactor>() is not { PowerOn: false } ||
                item.Connections == null || item.Connections.Any(c => c.Wires.Count > 0)) { continue; }
            if (items.Any(other => other.Submarine == item.Submarine && other.Prefab == item.Prefab &&
                other.Scale >= item.Scale * 10 && other.GetComponent<Reactor>() is { } reactor &&
                reactor.powerOuts.Any(output => output.Recipients.Count > 0)))
            { items.RemoveAt(i); }
        }
        return items;
    }
}

// AIObjectiveLoop rounds a positive score below one down to zero. A small
// internal leak can therefore leave an explicit Fix Leaks order idle.
// Keep the target filters, per-leak ranking and autonomous priorities intact.
[HarmonyPatch(typeof(AIObjectiveFixLeaks), "GetTargetPriority")]
internal static class OrderedLeakPriority
{
    static void Postfix(AIObjectiveFixLeaks __instance, ref float __result)
    {
        if (NavigationSettings.Crew && __result is > 0 and < 1 &&
            __instance.objectiveManager.IsOrder(__instance))
        { __result = 1; }
    }
}

// Keep vanilla's eligibility checks. A usable hatch on the destination
// alone does not mean the repairer can cross the intervening vessels.
[HarmonyPatch(typeof(AIObjectiveFixLeaks), "IsValidTarget", typeof(Gap))]
internal static class DockedLeakTargets
{
    static void Postfix(AIObjectiveFixLeaks __instance, Gap __0, ref bool __result)
    {
        if (!NavigationSettings.Crew || !__result || __0.Submarine is not { } target ||
            __instance.character is not { Submarine: { } source, AIController: HumanAIController } actor) { return; }
        __result = DockingRoute.CanTraverse(source, target, actor);
    }
}

// An abandoned operation may remain in the objective list or be returned
// as the active order until the next update. Only filter ownership checks:
// cleanup and order management still need to see the original objective.
[HarmonyPatch]
internal static class OperationClaims
{
    static IEnumerable<MethodBase> TargetMethods()
    {
        yield return AccessTools.DeclaredMethod(typeof(HumanAIController), nameof(HumanAIController.IsItemTargetedBySomeone));
        // Vanilla checks the active operator, competing orders and equipment
        // priorities in predicates and local functions. Ignore compiler numbering.
        foreach (var method in typeof(AIObjectiveOperateItem).GetNestedTypes(BindingFlags.NonPublic)
            .SelectMany(AccessTools.GetDeclaredMethods))
        {
            if (method.ReturnType != typeof(bool)) { continue; }
            if (method.Name.StartsWith("<IsItemOperatedByAnother>", StringComparison.Ordinal) ||
                method.Name.StartsWith("<GetPriority>g__IsAnotherOrderTargetingSameItem|", StringComparison.Ordinal) ||
                method.Name.StartsWith("<Act>b__", StringComparison.Ordinal) &&
                method.GetParameters() is [{ ParameterType: Type type }] && type == typeof(HumanAIController))
            { yield return method; }
        }
    }

    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
    {
        var active = AccessTools.DeclaredMethod(typeof(OperationClaims), nameof(ActiveOperation));
        var selection = AccessTools.PropertyGetter(typeof(Character), nameof(Character.SelectedItem));
        var selected = AccessTools.DeclaredMethod(typeof(OperationClaims), nameof(SelectedDevice));
        foreach (var instruction in instructions)
        {
            if (instruction.opcode == OpCodes.Isinst && Equals(instruction.operand, typeof(AIObjectiveOperateItem)))
            {
                instruction.opcode = OpCodes.Call;
                instruction.operand = active;
            }
            else if (instruction.Calls(selection))
            {
                instruction.opcode = OpCodes.Call;
                instruction.operand = selected;
            }
            yield return instruction;
        }
    }

    // Quick assignment checks selection before scanning the objective list.
    // Ignore only the stale selection of the bot that just yielded this device.
    private static Item? SelectedDevice(Character character)
    {
        var item = character.SelectedItem;
        if (item != null && NavigationSettings.Crew && character is { IsBot: true, IsPlayer: false,
            AIController: HumanAIController ai } && ai.ObjectiveManager.CurrentObjective is AIObjectiveOperateItem operation &&
            operation.GetTarget()?.Item == item && ActiveOperation(operation) == null) { return null; }
        return item;
    }

    private static AIObjectiveOperateItem? ActiveOperation(AIObjective? objective)
    {
        if (objective is not AIObjectiveOperateItem operation) { return null; }
        if (!NavigationSettings.Crew) { return operation; }
        for (var task = objective; task != null; task = task.SourceObjective)
        {
            if (task.Abandon) { return null; }
        }
        return operation;
    }
}

[HarmonyPatch(typeof(RepairTool), nameof(RepairTool.CrewAIOperate))]
internal static class LeakRepairProgress
{
    private const float AlignmentGrace = 0.35f;

    // FixLeak stops requesting a crouch while GoTo is acting. A standing
    // shoulder can stay out of range even directly over the breach.
    internal static void ApproachFloor(AIObjectiveGoTo move, Gap leak)
    {
        if (leak is not { IsHorizontal: false, Removed: false, Open: > 0 } || move.Target != leak ||
            move.character is not { CurrentHull: { } room,
                AnimController: HumanoidAnimController { InWater: false } anim } actor ||
            leak.Submarine != actor.Submarine || !leak.linkedTo.Contains(room)) { return; }

        var delta = actor.Position - leak.Position;
        if (Math.Abs(delta.X) >= 100 || delta.Y <= 0 || delta.Y >= move.CloseEnough) { return; }
        // Verify footing at the bottom rung before releasing the ladder.
        if (actor.IsClimbing)
        {
            anim.ForceRefreshFloorY();
            anim.RefreshFloorY(0, ignoreStairs: true);
        }
        // Finish dropping through a platform before welding the deck below.
        if (!anim.OnGround || anim.floorFixture?.Body.UserData is not Structure { IsPlatform: false }) { return; }
        if (actor.IsClimbing) { actor.StopClimbing(); }
        anim.Crouch();
    }

    // A tool may change hands or move to another section. Keep the working
    // position only for this operation, in the submarine's local coordinates.
    private sealed class WeldingState
    {
        internal Hull? WorkingRoom;
        internal Vector2 WorkingPosition;
        internal float Stalled;
        internal float SwimStalled;
        internal Item? WorkingLadder;
        internal int Attempts;
        internal Vector2? LastTarget;

        internal void RecordProgress(Character actor)
        {
            WorkingLadder = actor.IsClimbing ? actor.SelectedSecondaryItem : null;
            WorkingRoom = actor.IsClimbing ? null : actor.CurrentHull;
            WorkingPosition = actor.Position;
            Stalled = SwimStalled = 0;
            Attempts = 0;
            LastTarget = null;
        }
    }

    private static readonly ConditionalWeakTable<AIObjectiveOperateItem, WeldingState> welding = new();

    static bool Prefix(RepairTool __instance, Character character, AIObjectiveOperateItem objective, out float __state)
    {
        __state = 0;
        if (!NavigationSettings.Crew) { return true; }
        if (objective.OperateTarget is not Gap { ConnectedWall: not null, Open: > 0 } leak ||
            character.Submarine != leak.Submarine) { return true; }
        // Long repairs can exhaust a tank within a single operate objective.
        // Return to FixLeak's own refueling step without abandoning the section.
        if (__instance.Item.OwnInventory is { } inventory &&
            !inventory.AllItems.Any(i => i.HasTag(Tags.WeldingFuel) && i.Condition > 0) &&
            character.AIController is HumanAIController ai &&
            ai.ObjectiveManager.GetFirstActiveObjective<AIObjectiveFixLeak>() is { } repair &&
            repair.operateObjective == objective)
        {
            repair.RemoveSubObjective(ref repair.operateObjective);
            return false;
        }
        __state = leak.Open;
        return true;
    }

    static void Postfix(RepairTool __instance, Character character, AIObjectiveOperateItem objective,
        float deltaTime, float __state, bool __result)
    {
        if (__state <= 0 || __result || objective.OperateTarget is not Gap { Removed: false, Open: > 0 } leak) { return; }
        // A high-health wall may need much longer than the native timeout.
        // Only a successful weld on the requested section buys more time.
        bool progressing = leak.Open < __state;
        if (progressing) { __instance.repairTimer = 0; }
        if (character.AIController is not HumanAIController ai) { return; }
        var room = character.CurrentHull;
        if (!character.AnimController.InWater)
        {
            if (!character.IsClimbing && room?.Submarine != null && room.Submarine == character.Submarine &&
                leak.linkedTo.Contains(room) && objective.SourceObjective is AIObjectiveFixLeak)
            {
                MaintainFooting(ai, objective, __instance, leak, room, deltaTime, progressing);
            }
            return;
        }

        if (progressing)
        {
            // Reach is an estimate. Vanilla can keep welding from a ladder
            // just beyond it, so allow brief misses after a successful hit.
            if (character.IsClimbing) { welding.GetOrCreateValue(objective).RecordProgress(character); }
            else { welding.Remove(objective); }
            return;
        }
        if (room == null && !leak.IsRoomToRoom && NavigationWorld.OpenBreach(leak))
        { room = leak.linkedTo.OfType<Hull>().FirstOrDefault(); }
        if (room == null || room.Submarine != character.Submarine || !leak.linkedTo.Contains(room)) { return; }
        // Let native steering align the tool. Recover immediately if the
        // swimmer crosses the breach or drifts out of reach.
        float reach = __instance.CalculateReach(character);
        var state = welding.GetOrCreateValue(objective);
        state.SwimStalled += deltaTime;
        bool onWorkingLadder = character.IsClimbing && state.WorkingLadder != null &&
            state.WorkingLadder == character.SelectedSecondaryItem;
        if (state.SwimStalled < AlignmentGrace && character.CurrentHull == room &&
            (onWorkingLadder || Vector2.DistanceSquared(character.AnimController.AimSourceWorldPos, leak.WorldPosition) <= reach * reach))
        { return; }

        // A ladder can provide a stable welding position. Release it only
        // when the tool needs to be repositioned in the adjacent room.
        state.WorkingLadder = null;
        if (character.IsClimbing && character.CurrentHull == room) { character.StopClimbing(); }
        var normal = leak.IsHorizontal ? Vector2.UnitX : Vector2.UnitY;
        float side = Math.Sign(Vector2.Dot(room.Position - leak.Position, normal));
        if (side == 0) { return; }

        // A swimmer facing away has the aim source behind the working point.
        // Leave room to turn before the tool can start aiming again.
        var aimOffset = character.AnimController.AimSourceWorldPos - character.WorldPosition;
        float standOff = Math.Max(0, reach * 0.8f - Math.Max(0, Vector2.Dot(aimOffset, normal) * side));
        var target = leak.Position + normal * (side * standOff);
        var bounds = room.Rect;
        float margin = Math.Min(30, Math.Min(bounds.Width, bounds.Height) / 2);
        target = Vector2.Clamp(target, new(bounds.X + margin, bounds.Y - bounds.Height + margin),
            new(bounds.Right - margin, bounds.Y - margin));
        var offset = target - character.Position;
        ai.SteeringManager.Reset();
        ai.SteeringManager.SteeringManual(deltaTime, offset / Math.Max(40, offset.Length()));
    }

    private static void MaintainFooting(HumanAIController ai, AIObjectiveOperateItem objective, RepairTool tool,
        Gap leak, Hull room, float deltaTime, bool progressing)
    {
        var actor = ai.Character;
        var state = welding.GetOrCreateValue(objective);
        if (progressing) { state.RecordProgress(actor); }
        else
        {
            state.WorkingLadder = null;
            state.SwimStalled = 0;
            state.Stalled += deltaTime;
        }

        // Vanilla keeps walking toward the wall even while welding it. At
        // a step this can lift the aim source above the reach of the tool.
        if (state.WorkingRoom == room && state.Stalled < AlignmentGrace)
        {
            ai.SteeringManager.Reset();
            return;
        }
        // The native timer is reset every frame outside tool reach. Give
        // FixLeaks a chance to pick another target if neither approach worked.
        if (state.Stalled > tool.repairTimeOut)
        {
            objective.Abandon = true;
            return;
        }
        if (state.Attempts >= 2 || state.Stalled < state.Attempts + 1) { return; }
        state.Attempts++;
        Reposition(ai, objective, tool, leak, room, state);
    }

    private static void Reposition(HumanAIController ai, AIObjectiveOperateItem objective, RepairTool tool,
        Gap leak, Hull room, WeldingState state)
    {
        var actor = ai.Character;
        var shape = AgentShape.ForCharacter(ai);
        float reach = tool.CalculateReach(actor);
        var aim = actor.AnimController.AimSourceWorldPos - actor.WorldPosition;

        // Use the normal movement objective so the recovery follows the
        // mesh, including platform drops, instead of pushing through a wall.
        if (TryMove(room) || state.Attempts == 1) { return; }
        foreach (var entity in leak.linkedTo)
        {
            if (entity is Hull other && other != room && other.Submarine == actor.Submarine && TryMove(other)) { return; }
        }

        bool TryMove(Hull destination)
        {
            // Prefer a spot that has already worked. Exclude the current
            // and failed spots within GoTo's minimum arrival radius.
            if (WeldingPosition.Select(leak, destination, shape, aim, reach,
                working: state.WorkingRoom == destination ? state.WorkingPosition : null,
                failed: state.LastTarget) is not { } point) { return false; }
            var target = new OrderTarget(point.Point, destination);
            state.LastTarget = target.Position;
            double deadline = Timing.TotalTimeUnpaused + (room == destination ? 5 : 20);
            ai.SteeringManager.Reset();
            objective.AddSubObjective(new AIObjectiveGoTo(target, actor, ai.ObjectiveManager)
            {
                // Running off a short ledge can overshoot the landing.
                ForceWalkPermanently = destination == room,
                SpeakIfFails = false,
                requiredCondition = () => actor.CurrentHull == destination,
                AbortCondition = _ => leak.Removed || leak.Open <= 0 || destination.Removed ||
                    Timing.TotalTimeUnpaused > deadline
            });
            return true;
        }
    }
}
