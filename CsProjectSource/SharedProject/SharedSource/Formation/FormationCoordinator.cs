using Barotrauma;
using Microsoft.Xna.Framework;
namespace PathFindingRework;

internal static class FormationCoordinator
{
    private static readonly Dictionary<FormationGroup, FormationGroup.Group> groups = [];
    private static readonly Dictionary<Character, FormationSlot> slots = [];
    private static double next;
    internal static void Forget(Character actor)
    {
        slots.Remove(actor);
        foreach (var key in groups.Keys) { if (key.Target == actor) { groups.Remove(key); } }
        next = 0;
    }
    internal static void Clear() { groups.Clear(); slots.Clear(); next = 0; }
    internal static bool TryGet(Character actor, out FormationSlot slot) => slots.TryGetValue(actor, out slot);
    internal static IEnumerable<Vector2> Candidates(FormationSlot slot) =>
        groups.TryGetValue(slot.Key, out var group) ? group.Slots : Array.Empty<Vector2>();

    internal static void Update(SpatialHash snapshot)
    {
        if (Timing.TotalTime < next) { return; }
        using var sample = new NavigationMetrics.Sample(NavigationMetrics.Formation);
        next = Timing.TotalTime + 0.2;
        foreach (var group in groups.Values) { group.Members.Clear(); }
        foreach (var m in snapshot.Agents.Values)
        {
            if (!m.Active || FormationGroup.For(m.Actor) is not { } key || key.Target.Removed)
            { slots.Remove(m.Actor); continue; }
            if (!groups.TryGetValue(key, out var group)) { groups.Add(key, group = new()); }
            group.Members.Add(m);
        }
        foreach (var (key, group) in groups)
        {
            if (group.Members.Count == 0) { groups.Remove(key); continue; }
            if (group.Members.Count < 2 && key.Kind != FormationKind.Follow)
            { slots.Remove(group.Members[0].Actor); continue; }
            group.Members.Sort(static (a, b) => a.Actor.ID.CompareTo(b.Actor.ID));
            group.Generate(key, snapshot);
            // Reserve last frame's valid slots before allowing new members to compete.
            foreach (var m in group.Members)
            {
                if (slots.TryGetValue(m.Actor, out var old) && old.Key == key &&
                    old.Index < group.Slots.Count && !group.Used.Contains(old.Index) &&
                    Reachable(m, group.Slots[old.Index]))
                {
                    group.Used.Add(old.Index);
                    slots[m.Actor] = old with { Position = group.Slots[old.Index] };
                }
                else { slots.Remove(m.Actor); }
            }
            foreach (var m in group.Members)
            {
                if (slots.ContainsKey(m.Actor)) { continue; }
                int best = -1;
                float score = float.PositiveInfinity;
                var env = m.Actor.CurrentHull != null && m.Actor.AIController is HumanAIController human ?
                    new EnvironmentEvaluator(human) : null;
                for (int i = 0; i < group.Slots.Count; i++)
                {
                    if (group.Used.Contains(i)) { continue; }
                    var p = group.Slots[i];
                    float distance = Vector2.DistanceSquared(p, m.Position);
                    if (distance >= score) { continue; }
                    if (env != null && m.Actor.CurrentHull is Hull h)
                    { distance *= 1 + env.At(h, EnvironmentCostWorld.Get(h), p - h.WorldPosition).Total; }
                    if (distance >= score || !Reachable(m, p)) { continue; }
                    best = i; score = distance;
                }
                if (best < 0) { continue; }
                group.Used.Add(best);
                float approach = m.Actor.AIController is HumanAIController hAI ?
                    hAI.ObjectiveManager.GetLastActiveObjective<AIObjectiveGoTo>()?.CloseEnough ?? 0 : m.Radius * 2;
                slots[m.Actor] = new(key, best, group.Slots[best], approach);
            }
        }
    }

    private static bool Reachable(AvoidanceAgent m, Vector2 point) =>
        BoundaryConstraints.Fits(m.Actor, AgentShape.ForCharacter(m.Actor.AIController), m.Position, point);

    internal static Vector2 Guide(AvoidanceAgent m, Vector2 preferred)
    {
        if (!slots.TryGetValue(m.Actor, out var slot) || slot.Key.Target.Removed ||
            slot.Key.Kind != FormationKind.Swarm && m.Actor.AIController is EnemyAIController enemy &&
            enemy.SelectedAiTarget?.Entity != slot.Key.Target) { return preferred; }
        var offset = slot.Position - m.Position;
        float dist = offset.Length();
        if (dist <= 1) { return preferred; }
        if (slot.Key.Kind != FormationKind.Swarm)
        {
            float range = Vector2.Distance(slot.Key.Target.WorldPosition, m.Position);
            if (range <= slot.Approach || range > Math.Max(650, slot.Approach * 2) ||
                slot.Key.Kind == FormationKind.Pursuit && dist < m.Radius) { return preferred; }
        }
        if (Vector2.Dot(offset, preferred) < 0 && slot.Key.Kind != FormationKind.Swarm) { return preferred; }
        return Vector2.Lerp(preferred, offset / dist * preferred.Length(), slot.Key.Kind == FormationKind.Swarm ? 0.35f : 0.65f);
    }
}