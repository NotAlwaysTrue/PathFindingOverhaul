using Barotrauma;
using HarmonyLib;
using Microsoft.Xna.Framework;
namespace PathFindingOverhaul;

internal static class FormationCoordinator
{
    private static readonly Dictionary<FormationGroup, FormationGroup.Group> groups = [];
    private static readonly Dictionary<Character, FormationSlot> slots = [];
    private const double RefreshInterval = 0.2;
    private const double PursuitGrace = 0.55;
    private static double next;
    internal static bool Due => Timing.TotalTime >= next;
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

    // Keep an existing pursuit slot across brief target selection gaps. Guide
    // still requires a live matching intent before it will steer the animal.
    internal static bool Grace(FormationSlot slot,double now,CharacterTeamType team) =>
        slot.Key.Kind == FormationKind.Pursuit && slot.PursuitUntil > now && slot.Key.Team == team;
    internal static bool Keep(float danger) => danger <= 0;
    internal static float Score(float distance,float danger) => distance + (10000 + distance) * danger;

    private static FormationGroup? GroupFor(Character actor)
    {
        if (actor.AIController is EnemyAIController { State: AIState.Idle } enemy &&
            slots.TryGetValue(actor, out var old) && Grace(old,Timing.TotalTime,actor.TeamID) &&
            old.Key.Target is not Character { IsDead: true } &&
            (enemy.SelectedAiTarget == null || enemy.SelectedAiTarget.Entity == old.Key.Target))
        { return old.Key; }
        return FormationGroup.For(actor);
    }

    private static FormationSlot Assign(FormationGroup key, AvoidanceAgent m, int index, Vector2 position)
    {
        double until = 0;
        if (key.Kind == FormationKind.Pursuit)
        {
            until = m.Actor.AIController is EnemyAIController { State: AIState.Idle }
                ? slots.GetValueOrDefault(m.Actor).PursuitUntil : Timing.TotalTime + PursuitGrace;
        }
        return new(key, index, position, m.Radius * (key.Kind == FormationKind.Follow ? 0.5f : 2), until);
    }

    internal static bool TryActive(Character actor, out FormationSlot slot) =>
        slots.TryGetValue(actor, out slot) && !slot.Key.Target.Removed && FormationGroup.For(actor) == slot.Key;

    internal static void Update(SpatialHash snapshot)
    {
        if (Timing.TotalTime < next) { return; }
        using var sample = new NavigationMetrics.Sample(NavigationMetrics.Formation);
        next = Timing.TotalTime + RefreshInterval;
        foreach (var actor in slots.Keys)
        {
            if (!snapshot.Agents.ContainsKey(actor)) { slots.Remove(actor); }
        }
        foreach (var group in groups.Values) { group.Members.Clear(); }
        foreach (var m in snapshot.Agents.Values)
        {
            if (!m.Active || GroupFor(m.Actor) is not { } key || key.Target.Removed)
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
                    Reachable(m, group.Slots[old.Index]) && !Dangerous(m, group.Slots[old.Index]))
                {
                    group.Used.Add(old.Index);
                    slots[m.Actor] = Assign(key, m, old.Index, group.Slots[old.Index]);
                }
                else { slots.Remove(m.Actor); }
            }
            foreach (var m in group.Members)
            {
                if (slots.ContainsKey(m.Actor)) { continue; }
                int best = -1;
                float score = float.PositiveInfinity;
                var env = NavigationSettings.Environment && m.Actor.CurrentHull != null && m.Actor.AIController is HumanAIController human ?
                    new EnvironmentEvaluator(human) : null;
                for (int i = 0; i < group.Slots.Count; i++)
                {
                    if (group.Used.Contains(i)) { continue; }
                    var p = group.Slots[i];
                    float distance = Vector2.DistanceSquared(p, m.Position);
                    if (distance >= score) { continue; }
                    if (env != null && m.Actor.CurrentHull is Hull h)
                    { distance = Score(distance,env.At(h, EnvironmentCostWorld.Get(h), p - h.WorldPosition).Total); }
                    if (distance >= score || !Reachable(m, p)) { continue; }
                    best = i; score = distance;
                }
                if (best < 0) { continue; }
                group.Used.Add(best);
                slots[m.Actor] = Assign(key, m, best, group.Slots[best]);
            }
        }
    }

    private static bool Dangerous(AvoidanceAgent member, Vector2 point) =>
        NavigationSettings.Environment && member.Actor.CurrentHull is Hull room &&
        member.Actor.AIController is HumanAIController human &&
        !Keep(new EnvironmentEvaluator(human).At(room,EnvironmentCostWorld.Get(room),point - room.WorldPosition).Total);

    private static bool Reachable(AvoidanceAgent m, Vector2 point) =>
        BoundaryConstraints.Fits(m.Actor, AgentShape.ForCharacter(m.Actor.AIController), m.Position, point);

    internal static Vector2 Guide(AvoidanceAgent m, Vector2 preferred)
    {
        if (!TryActive(m.Actor, out var slot)) { return preferred; }
        var offset = slot.Position - m.Position;
        float dist = offset.Length();
        if (slot.Key.Kind == FormationKind.Follow)
        {
            // Keep long-range navigation and slow down near the slot.
            if (dist > 650) { return preferred; }
            if (dist <= slot.Approach) { return Vector2.Zero; }
            return offset / dist * Math.Min(preferred.Length(), dist / (float)RefreshInterval);
        }
        if (dist <= 1) { return preferred; }
        if (slot.Key.Kind == FormationKind.Swarm)
        {
            // Preserve local flocking near the slot, but let stragglers turn back.
            float weight = MathHelper.Lerp(0.35f, 0.6f, Math.Clamp((dist / slot.Approach - 1) / 2, 0, 1));
            return Vector2.Lerp(preferred, offset / dist * preferred.Length(), weight);
        }
        float range = Vector2.Distance(slot.Key.Target.WorldPosition, m.Position);
        if (range <= slot.Approach || range > Math.Max(650, slot.Approach * 2) ||
            dist < m.Radius || Vector2.Dot(offset, preferred) < 0)
        {
            return preferred;
        }
        return Vector2.Lerp(preferred, offset / dist * preferred.Length(), 0.65f);
    }
}

// Native follow distance grows with crew size. Only use slot arrival for the
// current swimming order, never while fetching equipment or crossing an airlock.
[HarmonyPatch(typeof(AIObjectiveGoTo), nameof(AIObjectiveGoTo.IsCloseEnough), MethodType.Getter)]
internal static class FollowArrival
{
    static void Postfix(AIObjectiveGoTo __instance, ref bool __result)
    {
        if (!NavigationSettings.Crew || !NavigationSettings.Avoidance || !__instance.IsFollowOrder ||
            __instance.objectiveManager.CurrentObjective != __instance ||
            !FormationCoordinator.TryActive(__instance.character, out var slot) ||
            !AvoidanceAgent.Autonomous(__instance.character)) { return; }
        __result = Vector2.DistanceSquared(__instance.character.WorldPosition, slot.Position) <= slot.Approach * slot.Approach;
    }
}
