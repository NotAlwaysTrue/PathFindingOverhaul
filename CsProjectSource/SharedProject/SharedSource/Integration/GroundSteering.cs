using Barotrauma;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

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
