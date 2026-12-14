using System.Reflection;
using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Items.Components;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

// Decide at the point where vanilla builds its node filter and reviews the
// current path. Never persist a permission on a moving target or a repeat order.
[HarmonyPatch(typeof(AIObjectiveGoTo), "Act")]
internal static class ExteriorTaskRoutes
{
    static void Prefix(AIObjectiveGoTo __instance)
    {
        if (!NavigationSettings.Crew) { return; }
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
        if (source != null)
        {
            // A wall, leak or hatch may be centered outside its room. Its
            // owning vessel still determines whether the trip is internal.
            var destination = target.Submarine ?? Hull.FindHull(target.WorldPosition)?.Submarine;
            if (destination != null && source.IsConnectedTo(destination)) { return false; }
        }
        else if (target is Hull)
        {
            // An actor already in the water must be able to re-enter a room.
            return true;
        }

        // Native exploration, return and follow orders opt in themselves.
        // Only direct movement orders and the actual rescue leg may opt in
        // implicitly. Fetching supplies for a rescue is still an indoor task.
        if (move.AllowGoingOutside || move.objectiveManager.IsOrder(move)) { return true; }
        return target is Character patient && !patient.IsDead &&
            move.objectiveManager.GetFirstActiveObjective<AIObjectiveRescue>() is { } rescue &&
            rescue.Target == patient && rescue.goToObjective == move;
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

// A miniature, unwired copy can still match the reactor order and win the
// autonomous random selection. Leave explicit orders and backup reactors alone.
[HarmonyPatch(typeof(OrderPrefab), nameof(OrderPrefab.GetMatchingItems), typeof(Submarine), typeof(bool),
    typeof(CharacterTeamType?), typeof(Character), typeof(Identifier))]
internal static class ReactorOrderTargets
{
    static void Postfix(OrderPrefab __instance, List<Item> __result)
    {
        if (!NavigationSettings.Crew || __instance.Identifier != "operatereactor" || __result.Count < 2) { return; }
        for (int i = __result.Count - 1; i >= 0; i--)
        {
            var item = __result[i];
            if (!item.Prefab.RequireBodyInsideTrigger || item.Prefab.Triggers.Length == 0 ||
                item.GetComponent<Reactor>() is not { PowerOn: false } ||
                item.Connections == null || item.Connections.Any(c => c.Wires.Count > 0)) { continue; }
            if (__result.Any(other => other.Submarine == item.Submarine && other.Prefab == item.Prefab &&
                other.Scale >= item.Scale * 10 && other.GetComponent<Reactor>() is { } reactor &&
                reactor.powerOuts.Any(output => output.Recipients.Count > 0)))
            { __result.RemoveAt(i); }
        }
    }
}

// The repair tool only works in the leak's submarine. A docked drone can
// belong to the crew while every hatch into it is too small for this bot.
[HarmonyPatch(typeof(AIObjectiveFixLeaks), "IsValidTarget", typeof(Gap))]
internal static class DockedLeakTargets
{
    static void Postfix(AIObjectiveFixLeaks __instance, Gap __0, ref bool __result)
    {
        if (!NavigationSettings.Crew || !__result || __0.Submarine is not Submarine target || __instance.character is not
            { Submarine: { } source, AIController: HumanAIController ai } || source == target) { return; }
        var shape = AgentShape.ForCharacter(ai);
        bool docked = false;
        foreach (var port in DockingPort.List)
        {
            if (port.Item.Submarine != target || !port.Docked || port.DockingTarget is not { } peer) { continue; }
            docked = true;
            // The temporary gap belongs to just one port. Some small craft
            // have this opening but no separate door component on either side.
            if (Fits(port.gap ?? peer.gap) && Fits(port.Door?.LinkedGap) && Fits(peer.Door?.LinkedGap)) { return; }
        }
        if (docked) { __result = false; }

        bool Fits(Gap? gap) => gap == null ||
            gap.CanFitThrough(shape.RequiredOpening(gap)) ||
            shape.Crouching() is { } low && gap.CanFitThrough(low.RequiredOpening(gap));
    }
}

[HarmonyPatch(typeof(RepairTool), nameof(RepairTool.CrewAIOperate))]
internal static class LeakRepairProgress
{
    // A tool may change hands or move to another section. Keep the working
    // position only for this operation, in the submarine's local coordinates.
    private sealed class WeldingState
    {
        internal Hull? WorkingRoom;
        internal Vector2 WorkingPosition;
        internal float Stalled;
        internal int Attempts;
        internal Vector2? LastTarget;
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
        if (character.IsClimbing && character.AnimController.InWater && leak.linkedTo.Contains(character.CurrentHull))
        { character.StopClimbing(); }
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

        // Swimming past the breach can push the nozzle through the wall.
        // Hold a working distance on the inside and keep the native aim and tool checks.
        if (progressing) { welding.Remove(objective); }
        if (room == null && !leak.IsRoomToRoom && NavigationWorld.OpenBreach(leak))
        { room = leak.linkedTo.OfType<Hull>().FirstOrDefault(); }
        if (room == null || room.Submarine != character.Submarine || !leak.linkedTo.Contains(room)) { return; }
        var normal = leak.IsHorizontal ? Vector2.UnitX : Vector2.UnitY;
        float side = Math.Sign(Vector2.Dot(room.Position - leak.Position, normal));
        if (side == 0) { return; }
        float reach = __instance.CalculateReach(character);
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
        if (progressing)
        {
            state.WorkingRoom = room;
            state.WorkingPosition = actor.Position;
            state.Stalled = 0;
            state.Attempts = 0;
            state.LastTarget = null;
        }
        else { state.Stalled += deltaTime; }

        // Vanilla keeps walking toward the wall even while welding it. At
        // a step this can lift the aim source above the reach of the tool.
        if (state.WorkingRoom == room && state.Stalled < 0.35f)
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
