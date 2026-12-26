using Barotrauma;
using Microsoft.Xna.Framework;
using FarseerPhysics;
namespace PathFindingOverhaul;

internal readonly record struct FormationSlot(FormationGroup Key, int Index, Vector2 Position, float Approach,
    double PursuitUntil = 0);
internal enum FormationKind : byte { Swarm, Pursuit, Follow }

internal readonly record struct FormationGroup(FormationKind Kind, Entity Target, CharacterTeamType Team)
{
    internal static FormationGroup? For(Character actor)
    {
        if (NavigationSettings.Crew && actor.AIController is HumanAIController human && actor.AnimController.InWater &&
            human.ObjectiveManager?.CurrentObjective is AIObjectiveGoTo
                { IsFollowOrder: true, CurrentSubObjective: null, Target: Character leader } &&
            leader is { Removed: false, IsDead: false, Enabled: true, AnimController.InWater: true } &&
            actor.CurrentHull == leader.CurrentHull)
        { return new(FormationKind.Follow, leader, actor.TeamID); }
        if (actor.AIController is not EnemyAIController enemy) { return null; }
        if (enemy.State is AIState.Attack or AIState.Aggressive &&
            enemy.SelectedAiTarget?.Entity is Entity { Removed: false } target && target is not Character { IsDead: true })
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
        private Vector2 lastHeading;
        internal void Generate(FormationGroup key, SpatialHash snapshot)
        {
            Used.Clear(); Slots.Clear();
            Vector2 center = Vector2.Zero, forward = Vector2.Zero;
            float spacing = 24;
            foreach (var m in Members)
            {
                center += m.Position; forward += m.Velocity;
                spacing = Math.Max(spacing, m.Radius * (key.Kind == FormationKind.Follow ? 2.6f : 2.1f));
                if (key.Kind == FormationKind.Swarm && m.Actor.AIController is EnemyAIController { SwarmBehavior: { } swarm })
                {
                    // Do not ask the native flock to swim inside its separation distance.
                    spacing = Math.Max(spacing, ConvertUnits.ToDisplayUnits(swarm.minDistFromClosest));
                }
            }
            center /= Members.Count; forward /= Members.Count;
            if (key.Kind == FormationKind.Swarm) { center += forward * 0.35f; }
            else
            {
                if (key.Target is Character c && snapshot.Agents.TryGetValue(c, out var target) && target.Velocity.LengthSquared() > 25)
                { forward = lastHeading = target.Velocity; }
                // Do not spin the fan around a stopped leader as followers settle.
                else if (key.Kind == FormationKind.Follow && lastHeading != Vector2.Zero) { forward = lastHeading; }
                else { forward = lastHeading = key.Target.WorldPosition - center; }
                center = key.Target.WorldPosition;
            }
            float angle = forward.LengthSquared() > 1 ? MathF.Atan2(-forward.Y, -forward.X) : 0;
            if (key.Kind == FormationKind.Swarm) { Slots.Add(center); }
            bool follow = key.Kind == FormationKind.Follow;
            for (int ring = 1; Slots.Count < Members.Count + 4; ring++)
            {
                // Keep followers in the rear quadrant. A chord of one spacing
                // between neighbors gives each ring room for local avoidance.
                float step = follow ? 2 * MathF.Asin(0.5f / ring) : MathF.Tau / (6 * ring);
                int count = follow ? 1 + (int)(MathF.PI / 2 / step) : 6 * ring;
                float start = follow ? angle - (count - 1) * step * 0.5f : angle;
                for (int i = 0; i < count; i++)
                {
                    float theta = start + step * i;
                    Slots.Add(center + new Vector2(MathF.Cos(theta), MathF.Sin(theta)) * (ring * spacing));
                }
            }
        }
    }
}
