using System.Runtime.CompilerServices;
using Barotrauma;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

[HarmonyPatch(typeof(Character), nameof(Character.ApplyMovementLimits))]
internal static class AvoidanceWorld
{
    internal sealed class State
    {
        internal readonly OrcaSolver Solver = new();
        internal readonly BoundaryConstraints Bounds = new();
        internal Vector2 Preferred, Result;
        internal double Next;
    }
    private static readonly SpatialHash hash = new();
    private static readonly List<AvoidanceAgent> nearby = [];
    private static readonly ConditionalWeakTable<Character, State> states = new();
    private static double captured = -1;
    internal static Vector2 Fallback(OrcaSolver solver, int hard, Vector2 desired, float speed)
    {
        var candidate = desired.ClampLength(speed);
        return solver.Feasible(candidate,hard) ? candidate : Vector2.Zero;
    }

    private const float Horizon = 0.5f;

    // Full-speed prediction can overshoot a nearby swim node or the final
    // tool approach, where vanilla already finished the path and steers by hand.
    private static Vector2 ShorterSwim(AvoidanceAgent self, AgentShape shape, OrcaSolver solver,
        int hard, Vector2 desired, float speed)
    {
        var actor = self.Actor;
        if (actor.CurrentHull is not { } room || actor.AIController is not HumanAIController)
        { return Vector2.Zero; }

        // Keep the same prediction horizon and validate each reduced speed
        // against both the solver's wall constraints and the room geometry.
        var candidate = desired.ClampLength(speed);
        for (int i = 0; i < 4; i++)
        {
            candidate *= 0.5f;
            var end = self.Position + candidate * Horizon;
            if (Submarine.RectContains(room.WorldRect, end) && solver.Feasible(candidate, hard) &&
                BoundaryConstraints.Fits(actor, shape, self.Position, end))
            { return candidate; }
        }
        return Vector2.Zero;
    }

    internal static void Prepare()
    {
        if (GameMain.NetworkMember?.IsClient == true) { return; }
        int count = Character.CharacterList.Count;
        hash.Agents.EnsureCapacity(count);
        nearby.EnsureCapacity(count);
        foreach (var c in Character.CharacterList)
        {
            if (!c.Removed && c.IsAIControlled && c.AnimController is { InWater: true })
            { states.GetOrCreateValue(c); }
        }
    }
    internal static void Forget(Character actor)
    {
        states.Remove(actor);
        FormationCoordinator.Forget(actor);
        captured = -1;
    }
    internal static State? Current(Character c) => states.TryGetValue(c, out var state) ? state : null;
    internal static void Clear()
    {
        hash.Clear(); nearby.Clear(); states.Clear(); captured = -1; FormationCoordinator.Clear();
    }

    private static void Postfix(Character __instance, ref Vector2 __result)
    {
        var c = __instance;
        if (!NavigationSettings.Avoidance || GameMain.NetworkMember?.IsClient == true || !NavigationWorld.Instance.Frozen ||
            !AvoidanceAgent.Autonomous(c)) { return; }
        // A follower can already be inside vanilla's stopping radius before the
        // first slot assignment. Refresh its slot without inventing movement.
        if (__result == Vector2.Zero && (!FormationCoordinator.Due ||
            c.AIController is not HumanAIController || FormationGroup.For(c) == null)) { return; }
        using var timing = new SimulationTime.Section();
        var state = states.GetOrCreateValue(c);
        var desired = ConvertUnits.ToDisplayUnits(__result);
        if (Timing.TotalTime < state.Next && Vector2.DistanceSquared(desired, state.Preferred) < 0.01f * desired.LengthSquared())
        {
            if (state.Result == state.Preferred) { return; }
            __result = ConvertUnits.ToSimUnits(state.Result.ClampLength(desired.Length()));
            return;
        }
        if (captured != Timing.TotalTime)
        {
            captured = Timing.TotalTime;
            using (new NavigationMetrics.Sample(NavigationMetrics.Solving)) { hash.Capture(); }
            FormationCoordinator.Update(hash);
        }
        if (__result == Vector2.Zero || !hash.Agents.TryGetValue(c, out var self) || !self.Active) { return; }
        using var sample = new NavigationMetrics.Sample(NavigationMetrics.Solving);
        state.Next = Timing.TotalTime + 1.0 / 30 - 1e-6;
        state.Preferred = desired;
        Vector2 preferred = FormationCoordinator.Guide(self, desired);
        var solver = state.Solver;
        solver.Lines.Clear();
        state.Bounds.Collect(self, preferred, solver, hash, nearby);
        int hard = solver.Lines.Count;
        var velocity = self.Velocity - ConvertUnits.ToDisplayUnits(c.Submarine?.Velocity ?? Vector2.Zero);
        foreach (var n in state.Bounds.Obstacles)
        {
            solver.Add(n.Offset, velocity - n.Velocity, velocity, self.Radius + n.Radius, 1.2f, 1f / 30, n.Share, c.ID < n.Id);
        }
        var result = solver.Lines.Count == 0 ? preferred : solver.Solve(preferred, desired.Length(), hard);
        if (!solver.Feasible(result, hard)) { result = Vector2.Zero; }
        var shape = AgentShape.ForCharacter(c.AIController);
        if (result != Vector2.Zero && !BoundaryConstraints.Fits(c, shape, self.Position, self.Position + result * Horizon))
        {
            // A sideways correction can enter an inaccessible region near a portal.
            // Keep the route heading and the reduction in speed, never accelerate.
            float speed = result.Length();
            var fallback = Fallback(solver,hard,desired,speed);
            result = fallback != Vector2.Zero && fallback != result &&
                BoundaryConstraints.Fits(c, shape, self.Position, self.Position + fallback * Horizon)
                ? fallback : ShorterSwim(self,shape,solver,hard,desired,speed);
        }
        state.Result = result;
        __result = ConvertUnits.ToSimUnits(result);
    }
}
