using Barotrauma;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// FishAnimController reapplies the walking angle even during a climb. A
// horizontal capsule can catch both lips of a hatch on the way up.
[HarmonyPatch(typeof(FishAnimController), "UpdateAnim")]
internal static class PetClimbing
{
    static void Postfix(FishAnimController __instance, float deltaTime)
    {
        if (!NavigationSettings.Creatures || __instance.InWater ||
            __instance.Character is not { AIController: EnemyAIController { PetBehavior: not null,
                PathSteering.CurrentPath: { Unreachable: false, CurrentNode: { Ladders: { } ladder } node } path } ai,
                CanMove: true, IsRagdolled: false, IsIncapacitated: false } actor ||
            GameMain.NetworkMember is { IsClient: true } ||
            !PetNavigation.Applies(actor,actor.Submarine) ||
            !Navigator.Routes.TryGetValue(path,out var route) || !route.Shape.PetInterior) { return; }
        var hatch = node.ConnectedDoor ?? path.NextNode?.ConnectedDoor ?? path.PrevNode?.ConnectedDoor;
        if (hatch is not { IsHorizontal: true, LinkedGap: { IsRoomToRoom: true } gap } ||
            hatch.Item.Submarine != actor.Submarine) { return; }

        // Follow adds a second reaction radius while moving. Seeing the owner
        // through a hatch can otherwise stop the pet just short of the ladder.
        if (ai.State is AIState.Protect or AIState.Follow &&
            ai.SelectedAiTarget.Entity is Character owner && owner.CurrentHull != actor.CurrentHull &&
            gap.linkedTo.Contains(owner.CurrentHull))
        { ai.movementMargin = 0; }
        if (__instance.CurrentGroundedParams is not { } walk) { return; }
        var collider = __instance.Collider;
        if (route.Shape.PetDrop && !actor.CanClimb)
        {
            // Gravity provides the downward motion. Align only while the
            // capsule is over the actual opening and the hatch is open.
            if (hatch.CanBeTraversed && (node.ConnectedGap == gap || path.NextNode?.ConnectedGap == gap) &&
                actor.Position.Y > gap.Position.Y &&
                Math.Abs(actor.Position.X - gap.Position.X) + route.Shape.Right < gap.Size / 2)
            { AlignCapsule(); }
            return;
        }
        if (!__instance.IsClimbing || !actor.CanClimb || actor.SelectedSecondaryItem != ladder.Item) { return; }

        // Follow may already have stopped requesting steering. Its current
        // node can still be the hatch even after reaching the landing.
        int exit = path.CurrentIndex;
        if (node.ConnectedGap == gap && path.NextNode?.Ladders == ladder) { exit++; }
        if (exit > 0 && path.Nodes[exit-1].ConnectedGap == gap &&
            exit + 1 < path.Nodes.Count && path.Nodes[exit+1] is { Ladders: null } next &&
            actor.CurrentHull == path.Nodes[exit].CurrentHull && next.CurrentHull == actor.CurrentHull &&
            AtLanding(__instance,path.Nodes[exit],gap))
        {
            path.SkipToNode(exit+1);
            ai.PathSteering.Reset();
            actor.StopClimbing();
            __instance.IgnorePlatforms = false;
            __instance.TargetMovement = Vector2.UnitX * Math.Sign(next.Position.X - actor.Position.X);
            return;
        }
        if (__instance.TargetMovement.Y > 0) { AlignCapsule(); }

        void AlignCapsule()
        {
            float width = 2 * collider.Radius + collider.Height * Math.Abs(MathF.Sin(walk.ColliderStandAngleInRadians));
            if (deltaTime <= 0 || collider.Height <= 0 || ConvertUnits.ToDisplayUnits(width) < gap.Size) { return; }
            collider.FarseerBody.FixedRotation = false;
            collider.AngularVelocity = Math.Clamp(MathUtils.GetShortestAngle(collider.Rotation,0) / deltaTime,-8,8);
        }
    }

    private static bool AtLanding(FishAnimController anim, WayPoint exit, Gap gap)
    {
        if (exit.Position.Y > gap.Position.Y)
        {
            // The whole capsule must clear the upper lip before turning flat.
            return anim.Character.Position.Y >= exit.Position.Y &&
                ConvertUnits.ToDisplayUnits(anim.GetColliderBottom().Y + anim.ColliderHeightFromFloor) >= gap.Rect.Y;
        }
        // UpdateClimbing stops pushing down at this height over a solid deck.
        float minHeight = anim.ColliderHeightFromFloor / 2 + anim.Collider.Height;
        return anim.floorFixture != null && anim.Character.Position.Y < gap.Rect.Y - gap.Rect.Height &&
            Math.Abs(anim.Collider.SimPosition.Y - anim.standOnFloorY - minHeight) <=
                ConvertUnits.ToSimUnits(Region.WalkBandHalfHeight);
    }
}
