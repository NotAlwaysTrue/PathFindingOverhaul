using Barotrauma;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal readonly record struct CrouchClearance(int HalfWidth, int HalfHeight, int HeightFromFloor)
{
    internal static CrouchClearance FromSize(float width, float height, float floorClearance) =>
        new((int)MathF.Ceiling(width / 2), (int)MathF.Ceiling(height / 2),
            AgentShape.CenterHeight(floorClearance,0,height));
}

internal readonly record struct AgentShape(int Left, int Bottom, int Right, int Top, bool Character, Submarine? Vessel,
    Identifier Species = default, bool Carried = false, bool Walk = true, bool Climb = true, Character? Actor = null,
    CrouchClearance Crouch = default, bool Crouches = false, Point GroundedHalfSize = default, int StandingOffset = 0)
{
    // Only the live crew search may price a passage after cutting a door.
    internal bool PlanStackCuts { get; init; }
    internal bool PetInterior { get; init; }
    // A one-way fall through an open hatch never grants climbing ability.
    internal bool PetDrop { get; init; }
    internal bool StableGait { get; init; }
    internal int WalkOffset => Crouches ? Crouch.HeightFromFloor : StandingOffset;

    // Use the controller's resting angle, never the live rotation while falling or swimming.
    // Height is the straight part of the capsule. Quantize only the final center to the mesh grid.
    internal static int CenterHeight(float clearance, float radius, float height, float angle = 0) =>
        Math.Max(1, (int)MathF.Round(clearance + radius + MathF.Abs(MathF.Cos(angle)) * height * 0.5f,
            MidpointRounding.AwayFromZero));

    internal static int StandingHeight(AnimController anim)
    {
        float angle = anim is FishAnimController { CurrentGroundedParams: { } grounded }
            ? grounded.ColliderStandAngleInRadians : 0;
        var main = anim.TryGetCollider(0,out var primary) && primary != null ? primary : anim.Collider;
        return CenterHeight(ConvertUnits.ToDisplayUnits(anim.ColliderHeightFromFloor),
            ConvertUnits.ToDisplayUnits(main.Radius), ConvertUnits.ToDisplayUnits(main.Height), angle);
    }

    internal bool CanCrouch => Crouch.HeightFromFloor > 0 && Crouch.HalfHeight < Top && !Carried;
    internal Vector2 Low => Crouches ? new(-Crouch.HalfWidth,-Crouch.HalfHeight) : new(Left,Bottom);
    internal Vector2 High => Crouches ? new(Crouch.HalfWidth,Crouch.HalfHeight) : new(Right,Top);

    // A flooded deck still uses its baked walking band. A long fish that turns
    // into its swim direction presents its broad side along that band, just
    // as it does on land. Keep the full length in the horizontal sweep.
    internal bool SwimsAlongDeck => GroundedHalfSize.X > GroundedHalfSize.Y &&
        Actor?.AnimController is FishAnimController { InWater: true, CurrentSwimParams.RotateTowardsMovement: true };

    internal bool UsesGroundedOpening(Gap gap, float centerY)
    {
        if (!Walk || WalkOffset == 0 || !gap.IsHorizontal || !gap.IsRoomToRoom || gap.ConnectedWall != null)
        { return false; }
        foreach (var link in gap.linkedTo)
        {
            if (link is Hull { WaterVolume: > 0 } hull && hull.WorldSurface >= centerY) { return SwimsAlongDeck; }
        }
        return true;
    }

    internal int RequiredOpening(Gap gap) => Crouches
        ? 2 * (gap.IsHorizontal ? Crouch.HalfHeight : Crouch.HalfWidth)
        : GroundedHalfSize != default && gap.IsHorizontal && UsesGroundedOpening(gap,NavigationWorld.PlannedOpening(gap,this).CenterY(gap))
            ? GroundedHalfSize.Y * 2 : gap.IsHorizontal ? Top - Bottom : Right - Left;
    internal static AgentShape ForVessel(Submarine sub)
    {
        // Docked borders are relative to the controlled vessel's origin.
        var bounds = sub.GetDockedBorders();
        return new(bounds.Left, bounds.Y - bounds.Height, bounds.Right, bounds.Y, false, sub);
    }

    internal static AgentShape Swimmer(float width, float height)
    {
        int x = (int)Math.Ceiling(width / 2), y = (int)Math.Ceiling(height / 2);
        return new(-x, -y, x, y, true, null);
    }

    internal static AgentShape ForCharacter(AIController ai, float minWidth = 0, bool planGaits = false)
    {
        var actor = ai.Character;
        var shape = Swimmer(Math.Max(minWidth, ConvertUnits.ToDisplayUnits(ai.ColliderWidth)), ConvertUnits.ToDisplayUnits(ai.ColliderLength)) with
        {
            Species = actor.SpeciesName, Carried = actor.SelectedBy != null,
            Walk = actor.AnimController.CanWalk, Climb = actor.CanClimb, Actor = actor,
            StandingOffset = actor.AnimController.CanWalk ? StandingHeight(actor.AnimController) : 0
        };
        if (shape.Walk && actor.AnimController is FishAnimController { CurrentGroundedParams: { } grounded })
        {
            float angle = grounded.ColliderStandAngleInRadians;
            float cos = Math.Abs(MathF.Cos(angle)), sin = Math.Abs(MathF.Sin(angle));
            // Plan once for the envelope of both resting postures. Steering
            // can otherwise invalidate its own path by starting to run.
            if (planGaits && ai is EnemyAIController && actor.CurrentHull != null &&
                actor.AnimController is FishAnimController { InWater: false } fish &&
                fish.FishWalkParams is { } walk && fish.FishRunParams is { } run &&
                (grounded == walk || grounded == run) &&
                walk.ColliderStandAngleInRadians != run.ColliderStandAngleInRadians)
            {
                float other = (grounded == walk ? run.ColliderStandAngleInRadians : walk.ColliderStandAngleInRadians);
                sin = Math.Max(sin, Math.Abs(MathF.Sin(other)));
                cos = Math.Max(cos, Math.Abs(MathF.Cos(other)));
                var body = fish.TryGetCollider(0,out var primary) && primary != null ? primary : fish.Collider;
                int second = CenterHeight(ConvertUnits.ToDisplayUnits(fish.ColliderHeightFromFloor),
                    ConvertUnits.ToDisplayUnits(body.Radius), ConvertUnits.ToDisplayUnits(body.Height), other);
                shape = shape with { StandingOffset = Math.Max(shape.StandingOffset,second), StableGait = true };
            }
            var size = ConvertUnits.ToDisplayUnits(new Vector2(ai.ColliderWidth, ai.ColliderLength));
            shape = shape with { GroundedHalfSize = new(
                (int)MathF.Ceiling(Math.Max(minWidth, cos * size.X + sin * size.Y) / 2 - 0.001f),
                (int)MathF.Ceiling((sin * size.X + cos * size.Y) / 2 - 0.001f)) };
        }
        if (ai is HumanAIController && actor.AnimController is HumanoidAnimController anim &&
            anim.TryGetCollider(1,out var collider))
        {
            var size = ConvertUnits.ToDisplayUnits(collider.GetSize());
            shape = shape with { Crouch = CrouchClearance.FromSize(Math.Max(minWidth,size.X),size.Y,
                ConvertUnits.ToDisplayUnits(anim.ColliderHeightFromFloor)) };
        }
        return shape;
    }

    internal AgentShape? Crouching() => Walk && CanCrouch ? this with { Crouches = true } : null;

    internal static AgentShape ForCollider(RagdollParams.ColliderParams collider)
    {
        float scale = collider.Ragdoll.LimbScale;
        float radius = ConvertUnits.ToSimUnits(collider.Radius) * scale;
        float width = ConvertUnits.ToSimUnits(collider.Width) * scale;
        float height = ConvertUnits.ToSimUnits(collider.Height) * scale;
        var size = PhysicsBody.DefineBodyShape(radius,width,height) switch
        {
            PhysicsBody.Shape.Circle => new Vector2(2 * radius),
            PhysicsBody.Shape.Capsule => new Vector2(2 * radius,height + 2 * radius),
            PhysicsBody.Shape.HorizontalCapsule => new Vector2(width + 2 * radius,2 * radius),
            _ => new Vector2(width,height)
        };
        size = ConvertUnits.ToDisplayUnits(size);
        return Swimmer(size.X,size.Y) with { StandingOffset = CenterHeight(
            collider.Ragdoll.ColliderHeightFromFloor * collider.Ragdoll.JointScale,
            collider.Radius * scale, collider.Height * scale) };
    }
}
