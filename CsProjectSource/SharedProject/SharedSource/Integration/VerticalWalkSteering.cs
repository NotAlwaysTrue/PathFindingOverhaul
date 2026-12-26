using Barotrauma;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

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
        if (path.IsAtEndNode &&
            actor.AIController is HumanAIController ai &&
            ai.ObjectiveManager.GetActiveObjective() is AIObjectiveGoTo { Target: OrderTarget target } order &&
            target.Hull == path.CurrentNode.CurrentHull &&
            (order.IsWaitOrder && RouteRecord.PendingDoorEntry(actor,target) ||
             actor.CurrentHull != target.Hull && route.PendingOrderEntry(actor,path,order.IsWaitOrder)))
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
