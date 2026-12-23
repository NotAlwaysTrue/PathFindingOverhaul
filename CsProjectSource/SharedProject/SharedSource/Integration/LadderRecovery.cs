using Barotrauma;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

[HarmonyPatch]
internal static class LadderRecovery
{
    internal static bool CanRecover(Character? actor) =>
        NavigationSettings.Crew && actor is { IsClimbing: true, IsBot: true, CanClimb: true, IsIncapacitated: false,
            SelectedItem: null, SelectedBy: null, SelectedSecondaryItem: { IsLadder: true, Removed: false } ladder,
            Submarine: { } sub, AnimController: HumanoidAnimController { InWater: false },
            AIController: HumanAIController { SteeringManager: IndoorsSteeringManager } } &&
        ladder.Submarine == sub && GameMain.NetworkMember is not { IsClient: true };

    // Idle also releases directly on arrival, using impact tolerance instead of
    // physical support. Finish the climb before it clears the path in that case.
    [HarmonyPrefix, HarmonyPatch(typeof(AIObjectiveIdle), "Act")]
    static bool FinishClimb(AIObjectiveIdle __instance, float deltaTime)
    {
        var actor = __instance.character;
        if (!CanRecover(actor) || __instance.currentTarget == null ||
            actor.CurrentHull != __instance.currentTarget || !__instance.IsSteeringFinished()) { return true; }
        LandWhileIdle(__instance,deltaTime);
        return false;
    }

    [HarmonyPrefix, HarmonyPatch(typeof(AIObjectiveIdle), nameof(AIObjectiveIdle.Wander))]
    static bool ResumeOrLand(AIObjectiveIdle __instance, float deltaTime)
    {
        var actor = __instance.character;
        if (!CanRecover(actor)) { return true; }
        var ai = (HumanAIController)actor.AIController;
        var steering = ai.PathSteering;
        // FindSafety and item tasks also call Wander. Never resume an old idle
        // destination on their behalf or replace the route they own.
        if (ai.ObjectiveManager.GetActiveObjective() == __instance)
        {
            if (__instance.currentTarget is { Removed: false, Submarine: { } sub } target &&
                !AIObjectiveIdle.IsForbidden(target) && !ai.UnsafeHulls.Contains(target) &&
                actor.Submarine.IsConnectedTo(sub) && __instance.IsSuitableSubmarine(sub))
            {
                steering.SteeringSeek(actor.GetRelativeSimPosition(target),1,
                    nodeFilter: node => node.Waypoint.CurrentHull is Hull room &&
                        (room == actor.CurrentHull || !ai.UnsafeHulls.Contains(room)),
                    endNodeFilter: node => node.Waypoint.CurrentHull == target &&
                        node.Waypoint.Ladders == null && node.Waypoint.Stairs == null);
                // No result yet means the search is waiting for the frame budget.
                if (steering.CurrentPath is not { Unreachable: true }) { return false; }
            }
            if (__instance.currentTarget != null)
            {
                __instance.currentTarget = null;
                __instance.newTargetTimer = 0;
            }
            // A freshly selected Idle may still have the interrupted task's route.
            steering.ResetPath();
        }
        LandWhileIdle(__instance,deltaTime);
        return false;
    }

    private static void LandWhileIdle(AIObjectiveIdle idle, float deltaTime)
    {
        var steering = idle.PathSteering;
        var actor = idle.character;
        var direction = Land(steering,(HumanoidAnimController)actor.AnimController);
        steering.SteeringManual(deltaTime,direction);
        // A broken deck can leave no support on this ladder. Let the usual
        // target search find a route off it instead of suspending Act forever.
        if (direction == Vector2.Zero && actor.IsClimbing &&
            idle.HumanAIController.ObjectiveManager.GetActiveObjective() == idle)
        {
            steering.ResetPath();
            idle.currentTarget = null;
            idle.newTargetTimer = Math.Min(idle.newTargetTimer,1);
        }
    }

    internal static Vector2 Land(IndoorsSteeringManager steering, HumanoidAnimController anim)
    {
        var actor = steering.character;
        steering.Reset();
        anim.IgnorePlatforms = false;
        anim.ForceRefreshFloorY();
        anim.RefreshFloorY(0,ignoreStairs: true);
        var feet = anim.GetColliderBottom();
        if (anim.OnGround && anim.floorFixture != null)
        {
            float rise = ConvertUnits.ToDisplayUnits(anim.standOnFloorY - feet.Y);
            if (Math.Abs(rise) <= Region.WalkBandHalfHeight)
            {
                actor.StopClimbing();
                return Vector2.Zero;
            }
            // A closing hatch may already be under the torso while the feet
            // are still below its surface. Climb clear before letting go.
            if (rise > 0)
            {
                anim.IgnorePlatforms = true;
                return Vector2.UnitY;
            }
        }
        anim.IgnorePlatforms = true;

        // Scan only this ladder in submarine coordinates. A platform can be
        // approached from below, a solid deck or a closed hatch cannot.
        var rect = actor.SelectedSecondaryItem.Rect;
        float standing = anim.Collider.SimPosition.Y - feet.Y;
        float top = ConvertUnits.ToSimUnits(rect.Y) - standing;
        float bottom = ConvertUnits.ToSimUnits(rect.Y - rect.Height) - standing;
        float below = float.NegativeInfinity, above = float.PositiveInfinity;
        GameMain.World.RayCast((fixture,point,normal,_) =>
        {
            if (fixture.IsSensor || fixture.Body.UserData is Submarine || normal.Y <= 0 ||
                (fixture.CollidesWith & Physics.CollisionCharacter) == 0) { return -1; }
            if (point.Y <= feet.Y) { below = Math.Max(below,point.Y); }
            else if (fixture.CollisionCategories == Physics.CollisionPlatform)
            { above = Math.Min(above,point.Y); }
            return -1;
        },new Vector2(feet.X,top),new Vector2(feet.X,bottom),Physics.CollisionPlatform | Physics.CollisionWall);

        if (above - feet.Y < feet.Y - below &&
            Submarine.PickBody(anim.Collider.SimPosition,new Vector2(feet.X,above + standing * 2),
                collisionCategory: Physics.CollisionWall,customPredicate: static f =>
                    f.Body.UserData is not Submarine && (f.CollidesWith & Physics.CollisionCharacter) != 0) == null)
        { return Vector2.UnitY; }
        return float.IsFinite(below) ? -Vector2.UnitY : Vector2.Zero;
    }
}
