using Barotrauma;
using FarseerPhysics;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal readonly record struct AvoidanceAgent(Character Actor, Body Body, Vector2 Position,
    Vector2 Velocity, float Radius, bool Active)
{
    internal static bool Autonomous(Character c) => c.IsAIControlled && c.AllowInput && !c.IsRagdolled &&
        !c.IsClimbing && c.SelectedBy == null && c.SelectedCharacter == null && c.AnimController.InWater && !c.IsDead && !c.Removed &&
        !c.AnimController.overrideTargetMovement.HasValue && c.AIController is not EnemyAIController { IsAttackRunning: true } &&
        (NavigationSettings.Crew || c.AIController is not HumanAIController human || NavigationSettings.FollowingMesh(human.SteeringManager)) &&
        c.AIController.SteeringManager is not IndoorsSteeringManager { CurrentPath.CurrentNode: { ConnectedGap: not null } or { Ladders: not null } };
    internal static AvoidanceAgent Capture(Character c, Body body)
    {
        var velocity = ConvertUnits.ToDisplayUnits(body.LinearVelocity + (c.Submarine?.Velocity ?? Vector2.Zero));
        Vector2 half = ConvertUnits.ToDisplayUnits(c.AnimController.Collider.GetSize()) * 0.5f;
        return new(c, body, c.WorldPosition, velocity, Math.Max(1, Math.Max(half.X, half.Y)), Autonomous(c));
    }
}