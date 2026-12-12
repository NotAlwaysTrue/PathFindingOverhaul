using Barotrauma;
using Microsoft.Xna.Framework;
namespace PathFindingRework;

internal readonly record struct FormationGroup(FormationKind Kind, Entity Target, CharacterTeamType Team)
{
    internal static FormationGroup? For(Character actor)
    {
        if (actor.AIController is HumanAIController human &&
            human.ObjectiveManager?.GetLastActiveObjective<AIObjectiveGoTo>() is { IsFollowOrder: true, Target: Character leader })
        { return new(FormationKind.Follow, leader, actor.TeamID); }
        if (actor.AIController is not EnemyAIController enemy) { return null; }
        if (enemy.State is AIState.Attack or AIState.Aggressive && enemy.SelectedAiTarget?.Entity is Entity target)
        { return new(FormationKind.Pursuit, target, actor.TeamID); }
        if (enemy.SwarmBehavior is { IsActive: true, Members.Count: > 1 } swarm)
        { return new(FormationKind.Swarm, swarm.Members[0], actor.TeamID); }
        return null;
    }

    internal sealed class Group
    {
        internal readonly List<AvoidanceAgent> Members = [];
        internal readonly List<Vector2> Slots = [];
        internal readonly HashSet<int> Used = [];
        internal void Generate(FormationGroup key, SpatialHash snapshot)
        {
            Used.Clear(); Slots.Clear();
            Vector2 center = Vector2.Zero, forward = Vector2.Zero;
            float spacing = 24;
            foreach (var m in Members)
            {
                center += m.Position; forward += m.Velocity;
                spacing = Math.Max(spacing, m.Radius * 2.1f);
            }
            center /= Members.Count; forward /= Members.Count;
            if (key.Kind == FormationKind.Swarm) { center += forward * 0.35f; }
            else
            {
                if (key.Target is Character c && snapshot.Agents.TryGetValue(c, out var target) && target.Velocity.LengthSquared() > 25)
                { forward = target.Velocity; }
                else { forward = key.Target.WorldPosition - center; }
                center = key.Target.WorldPosition;
            }
            float angle = forward.LengthSquared() > 1 ? MathF.Atan2(-forward.Y, -forward.X) : 0;
            if (key.Kind == FormationKind.Swarm) { Slots.Add(center); }
            bool follow = key.Kind == FormationKind.Follow;
            for (int ring = 1; Slots.Count < Members.Count + 4; ring++)
            {
                int count = (follow ? 3 : 6) * ring;
                for (int i = 0; i < count; i++)
                {
                    float theta = angle + (follow ? MathF.PI * ((i + 0.5f) / count - 0.5f) : MathF.Tau * i / count);
                    Slots.Add(center + new Vector2(MathF.Cos(theta), MathF.Sin(theta)) * (ring * spacing));
                }
            }
        }
    }
}