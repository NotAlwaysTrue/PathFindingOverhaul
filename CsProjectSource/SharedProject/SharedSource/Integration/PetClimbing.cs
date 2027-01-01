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
            __instance.Character is not { AIController: EnemyAIController {
                PathSteering.CurrentPath: { Unreachable: false, CurrentNode: { Ladders: { } ladder } node } path } ai,
                CanMove: true, IsRagdolled: false, IsIncapacitated: false } actor ||
            GameMain.NetworkMember is { IsClient: true } ||
            !Navigator.Routes.TryGetValue(path,out var route) ||
            !(route.Shape.PetInterior && PetNavigation.Applies(actor,actor.Submarine) ||
              route.Shape.PetDrop && PetNavigation.Pursuing(actor,actor.Submarine))) { return; }
        var hatch = node.ConnectedDoor ?? path.NextNode?.ConnectedDoor ?? path.PrevNode?.ConnectedDoor;
        int gateIndex = path.CurrentIndex;
        if (route.Shape.PetDrop && !actor.CanClimb && node.ConnectedGap == null)
        {
            // Water below the lip can split the vertical leg into many
            // samples. Follow only this ladder, up to the first real gate.
            while (gateIndex + 1 < path.Nodes.Count)
            {
                var step = path.Nodes[gateIndex + 1];
                if (step.Ladders != ladder || step.Stairs != null ||
                    step.Position.Y > path.Nodes[gateIndex].Position.Y ||
                    Math.Abs(step.Position.X - ladder.Item.Position.X) > Region.WalkBandHalfHeight) { break; }
                gateIndex++;
                if (step.ConnectedGap != null) { hatch = step.ConnectedDoor; break; }
                if (step.CurrentHull != actor.CurrentHull) { break; }
            }
        }
        // A refresh below the hatch starts on the ladder itself. The gate is
        // now behind the path, but vanilla still stops above the deck when
        // the upright collider is longer than its walking posture.
        if (hatch == null && actor.CanClimb && path.Nodes[0].Ladders == ladder &&
            node.CurrentHull == actor.CurrentHull && __instance.floorFixture != null &&
            (actor.SelectedSecondaryItem == null || actor.SelectedSecondaryItem == ladder.Item))
        {
            // Some fish stop at the first sample after a refresh, then
            // reattach to the bottom even when already standing on it.
            int last = 0;
            while (last + 1 < path.Nodes.Count && path.Nodes[last+1].Ladders == ladder)
            {
                var step = path.Nodes[last+1];
                if (step.CurrentHull != actor.CurrentHull || step.ConnectedGap != null ||
                    step.Stairs != null || step.Position.Y > path.Nodes[last].Position.Y) { return; }
                last++;
            }
            if (last < path.CurrentIndex || last + 1 >= path.Nodes.Count ||
                path.Nodes[0].ConnectedGap != null || path.Nodes[0].CurrentHull != actor.CurrentHull ||
                path.Nodes[0].Position.Y <= path.Nodes[last].Position.Y ||
                path.Nodes[last+1] is not { Ladders: null, ConnectedGap: null } deck ||
                deck.CurrentHull != actor.CurrentHull ||
                Math.Abs(deck.Position.Y - path.Nodes[last].Position.Y) > Region.WalkBandHalfHeight) { return; }
            // The animation can start another grab while settling through
            // the last walking band. The floor and the landing must agree.
            const float settling = 2 * Region.WalkBandHalfHeight;
            bool onDeck = Math.Abs(actor.Position.X - path.Nodes[last].Position.X) <= Region.WalkBandHalfHeight &&
                Math.Abs(actor.Position.Y - path.Nodes[last].Position.Y) <= settling &&
                Math.Abs(ConvertUnits.ToDisplayUnits(__instance.GetColliderBottom().Y - __instance.standOnFloorY)) <= settling;
            if (onDeck || last == path.CurrentIndex && __instance.IsClimbing &&
                __instance.TargetMovement.Y <= 0 && AtFloor(__instance))
            { Leave(last,deck); }
            return;
        }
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
            if (PetNavigation.SafeDrop(gap,actor) && path.Nodes[gateIndex].ConnectedGap == gap &&
                actor.Position.Y > gap.Position.Y &&
                Math.Abs(actor.Position.X - gap.Position.X) + route.Shape.Right < gap.Size / 2)
            {
                // Advance from the lip to the actual opening. Two successive
                // ladder markers otherwise request horizontal motion forever.
                if (gateIndex > path.CurrentIndex && path.Nodes[gateIndex].Position.Y < actor.Position.Y)
                { path.SkipToNode(gateIndex); }
                __instance.IgnorePlatforms = true;
                AlignCapsule();
            }
            return;
        }
        // Rotating against a closed hatch moves the body outside the ladder's
        // interaction trigger. Let vanilla keep its grip while waiting.
        if (!hatch.CanBeTraversed || !__instance.IsClimbing || !actor.CanClimb ||
            actor.SelectedSecondaryItem != ladder.Item) { return; }

        // Follow may already have stopped requesting steering. Its current
        // node can still be the hatch even after reaching the landing.
        int exit = path.CurrentIndex;
        if (node.ConnectedGap == gap && path.NextNode?.Ladders == ladder) { exit++; }
        var next = exit + 1 < path.Nodes.Count ? path.Nodes[exit+1] : null;
        if (exit > 0 && path.Nodes[exit-1].ConnectedGap == gap &&
            (next == null || next.Ladders == null && next.CurrentHull == actor.CurrentHull) &&
            actor.CurrentHull == path.Nodes[exit].CurrentHull &&
            AtLanding(__instance,path.Nodes[exit],gap))
        {
            Leave(exit,next);
            return;
        }
        if (__instance.TargetMovement.Y > 0 || __instance.TargetMovement.Y < 0 &&
            actor.Position.Y > gap.Position.Y &&
            Math.Abs(actor.Position.X - gap.Position.X) + route.Shape.Right < gap.Size / 2)
        { AlignCapsule(); }

        void Leave(int landing, WayPoint? after)
        {
            path.SkipToNode(landing+1);
            ai.PathSteering.Reset();
            if (__instance.IsClimbing) { actor.StopClimbing(); }
            __instance.IgnorePlatforms = false;
            __instance.TargetMovement = after == null ? Vector2.Zero :
                Vector2.UnitX * Math.Sign(after.Position.X - actor.Position.X);
        }

        void AlignCapsule()
        {
            float width = 2 * collider.Radius + collider.Height * Math.Abs(MathF.Sin(walk.ColliderStandAngleInRadians));
            if (deltaTime <= 0 || collider.Height <= 0 || ConvertUnits.ToDisplayUnits(width) < gap.Size) { return; }
            // Both vertical orientations have the same footprint. Keep the
            // upper-body interaction point on the ladder side of the capsule.
            float upright = __instance.IsClimbing && __instance.RagdollParams.IsSpritesheetOrientationHorizontal &&
                __instance.Dir > 0 ? MathF.PI : 0;
            collider.FarseerBody.FixedRotation = false;
            collider.AngularVelocity = Math.Clamp(MathUtils.GetShortestAngle(collider.Rotation,upright) / deltaTime,-8,8);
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
        return anim.Character.Position.Y < gap.Rect.Y - gap.Rect.Height && AtFloor(anim);
    }

    private static bool AtFloor(FishAnimController anim)
    {
        // UpdateClimbing stops pushing down at this height over a solid deck.
        float minHeight = anim.ColliderHeightFromFloor / 2 + anim.Collider.Height;
        return anim.floorFixture != null &&
            Math.Abs(anim.Collider.SimPosition.Y - anim.standOnFloorY - minHeight) <=
                ConvertUnits.ToSimUnits(Region.WalkBandHalfHeight);
    }
}
