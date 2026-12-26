using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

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
        // A wait point in a small room may already be within the vanilla
        // tolerance before the first path exists. Require entry across the door.
        if (__instance.IsWaitOrder && __instance.Target is OrderTarget point &&
            __instance.character.AIController is HumanAIController &&
            RouteRecord.PendingDoorEntry(__instance.character,point))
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

    // A ladder can continue through a closed hatch even when the route
    // walks off on this deck. Dense climb nodes below standing height keep
    // native steering pushing down against the hatch instead of releasing.
    private static bool LeaveLadderOnHatch(Character actor, HumanoidAnimController anim, SteeringPath path)
    {
        if (path.Unreachable || path.CurrentNode is not { Ladders: Ladder ladder, CurrentHull: Hull room } ||
            actor.CurrentHull != room || actor.SelectedSecondaryItem != ladder.Item ||
            !LadderRecovery.CanRecover(actor) || !anim.OnGround ||
            anim.floorFixture?.Body.UserData is not Item support ||
            support.GetComponent<Door>() is not { IsHorizontal: true, IsClosed: true, IsBroken: false, LinkedGap: { } gap } ||
            !gap.linkedTo.Contains(room) || !Navigator.Routes.TryGetValue(path,out var route)) { return false; }

        // GetColliderBottom includes the standing clearance. While climbing
        // only the physical capsule needs to clear the hatch before release.
        float rise = ConvertUnits.ToDisplayUnits(anim.standOnFloorY - anim.GetColliderBottom().Y);
        if (rise < -Region.WalkBandHalfHeight ||
            rise > ConvertUnits.ToDisplayUnits(anim.ColliderHeightFromFloor) + Region.WalkBandHalfHeight) { return false; }
        float floor = ConvertUnits.ToDisplayUnits(anim.standOnFloorY);
        float standing = floor + route.Shape.WalkOffset;
        for (int i = path.CurrentIndex; i < route.Steps.Length; i++)
        {
            var step = route.Steps[i];
            var node = step.Target;
            if (node.CurrentHull != room || node.ConnectedGap != null || node.IsInWater ||
                node.Stairs != null || node.Position.Y < floor ||
                node.Position.Y > standing + Region.WalkBandHalfHeight) { return false; }
            if (step.Action == NavAction.Climb && node.Ladders == ladder) { continue; }
            if (step.Action != NavAction.Walk || node.Ladders != null || step.DropSurface != null) { return false; }
            path.SkipToNode(i);
            return true;
        }
        return false;
    }

    static bool Prefix(IndoorsSteeringManager __instance, ref Vector2 __result)
    {
        if (__instance.character is not { AnimController: HumanoidAnimController anim } actor ||
            __instance.CurrentPath is not { } path) { return true; }
        AdvanceToLadderFoot(actor,path);
        if (!actor.IsClimbing) { return true; }
        if (LeaveLadderOnHatch(actor,anim,path))
        {
            anim.IgnorePlatforms = false;
            __instance.ResetY();
            actor.StopClimbing();
            __result = Vector2.UnitX * Math.Sign(path.CurrentNode.Position.X - actor.Position.X);
            return false;
        }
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
