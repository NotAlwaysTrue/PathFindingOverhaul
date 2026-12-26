using System.Reflection;
using System.Reflection.Emit;
using Barotrauma;
using Barotrauma.Items.Components;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// Simple physics collapses the limbs onto the collider center. A sensor
// at deck height needs the feet to reach its detection area on descent.
[HarmonyPatch(typeof(Ragdoll), nameof(Ragdoll.SimplePhysicsEnabled), MethodType.Setter)]
internal static class HatchDetection
{
    static void Prefix(Ragdoll __instance, ref bool __0)
    {
        if (__0 && !Ragdoll.ForceSimplePhysics && __instance.Character is { IsClimbing: true } actor &&
            NavigationWorld.Instance.NeedsHatchPhysics(actor))
        { __0 = false; }
    }
}

[HarmonyPatch(typeof(IndoorsSteeringManager), "GetDiffAndAdvance")]
internal static class DoorArrival
{
    // Only approach a visible button directly wired to this door, on this
    // side of the opening. Let vanilla choose and operate it in range.
    private static Item? FindControl(Character actor, Door door)
    {
        if (actor.CurrentHull == null || door.Item.Connections == null || actor.BothHandsDisabled) { return null; }
        Item? best = null;
        float nearest = float.PositiveInfinity;
        var origin = door.Item.WorldPosition;
        float side = NavigationWorld.DoorAxisOffset(door, actor.WorldPosition - origin);
        foreach (var input in door.Item.Connections)
        {
            if (input.Name is not ("toggle" or "set_state")) { continue; }
            foreach (var output in input.Recipients)
            {
                var item = output.Item;
                if (!output.IsOutput || item.CurrentHull != actor.CurrentHull || item.IsHidden ||
                    item.GetComponent<Controller>() is not { } button || !button.HasAccess(actor) ||
                    !actor.CanSeeTarget(item)) { continue; }
                var offset = item.WorldPosition - origin;
                if (NavigationWorld.DoorAxisOffset(door, offset) * side <= 0) { continue; }
                float distance = Vector2.DistanceSquared(item.WorldPosition,actor.WorldPosition);
                if (distance < nearest) { nearest = distance; best = item; }
            }
        }
        return best;
    }

    private static bool ApproachControl(IndoorsSteeringManager steering, Door door, Item button, out Vector2 direction)
    {
        direction = Vector2.Zero;
        var actor = steering.character;
        if (button.Removed || actor.CurrentHull != button.CurrentHull || actor.BothHandsDisabled ||
            !actor.CanSeeTarget(button)) { return false; }
        var delta = button.WorldPosition - actor.WorldPosition;
        if (actor.CanInteractWith(button) || delta.LengthSquared() <= button.InteractDistance * button.InteractDistance)
        {
            steering.checkDoorsTimer = 0;
            return false;
        }
        if (door.IsHorizontal)
        {
            if (!actor.IsClimbing || Math.Abs(delta.X) > button.InteractDistance) { return false; }
            direction.Y = Math.Sign(delta.Y);
        }
        else
        {
            if (actor.IsClimbing || Math.Abs(delta.Y) > button.InteractDistance) { return false; }
            direction.X = Math.Sign(delta.X);
        }
        return direction != Vector2.Zero;
    }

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
                (route.IsNearDoor(actor,door,node.WorldPosition) ||
                 world.WaitingAt(actor) is { Control: not null } pending && pending.Door == door))
            {
                if (!world.WaitForDoor(actor,door,out var wait))
                {
                    RouteInvalidation.Discard(__instance);
                    __result = Vector2.Zero;
                    return false;
                }
                // Keep the original steering and button logic running. A sensor
                // can require a closer approach or a limb moving on the ladder.
                StuckRecovery.HoldPosition(ai);
                if (float.IsPositiveInfinity(__instance.checkDoorsTimer)) { __instance.checkDoorsTimer = 0.3f; }
                if (wait.Elapsed >= 0.35 && !door.IsStuck && !door.IsJammed)
                {
                    if (!wait.CheckedControls)
                    {
                        wait.CheckedControls = true;
                        wait.NeedsFeet = door.IsHorizontal && actor.WorldPosition.Y > door.Item.WorldPosition.Y &&
                            door.Item.GetDirectlyConnectedComponent<MotionSensor>(static c => c.Name == "set_state")
                                is { Output: not ("" or "0") } sensor && sensor.TriggersOn(actor);
                        if (!wait.NeedsFeet && !door.HasIntegratedButtons)
                        { wait.Control = FindControl(actor,door); }
                    }
                    if (wait.Control is { } control)
                    {
                        if (ApproachControl(__instance,door,control,out var direction))
                        {
                            __result = direction;
                            return false;
                        }
                        wait.Control = null;
                    }
                }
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
