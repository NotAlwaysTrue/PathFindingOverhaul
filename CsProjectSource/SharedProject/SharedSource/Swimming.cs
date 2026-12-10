using System.Runtime.CompilerServices;
using Barotrauma;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal static class Swimming
{
    private sealed class State
    {
        internal PathFinder Finder = new([], true);
        internal SteeringPath? Route;
        internal Vector2 Goal;
        internal int Attempt;
        internal double NextQuery;
        internal string Mode = "";
    }
    private static readonly ConditionalWeakTable<Character, State> states = new();
    internal static void Clear() => states.Clear();
    internal static SteeringPath? Current(Character c) => states.TryGetValue(c, out var s) ? s.Route : null;

    internal static bool Eligible(SteeringManager m, out EnemyAIController ai)
    {
        ai = (m.host as EnemyAIController)!;
        return ai != null && m is not IndoorsSteeringManager && ai.Character.CurrentHull == null &&
            ai.Character.Submarine == null && ai.Character.AnimController.InWater && GameMain.NetworkMember?.IsClient != true;
    }

    internal static Vector2 Guide(EnemyAIController ai, Vector2 goal, string mode)
    {
        using var timing = new SimulationTime.Section();
        var state = states.GetOrCreateValue(ai.Character);
        var origin = ai.Character.WorldPosition;
        float radius = Math.Max(24, ai.MinGapSize * 0.5f);
        var route = state.Route;
        bool roaming = mode == "Wander";
        bool sameGoal = roaming || Vector2.DistanceSquared(state.Goal, goal) < Math.Max(150, radius) * Math.Max(150, radius);
        bool valid = route != null && !route.Finished && !route.Unreachable && Navigator.Routes.TryGetValue(route, out var record) && record.Valid(route);
        bool changed = state.Mode != mode || !sameGoal;
        if ((changed || !valid) && Timing.TotalTime >= state.NextQuery && FrameBudget.Available)
        {
            var shape = AgentShape.ForCharacter(ai);
            if (changed || state.Attempt == 0) { state.Goal = goal; state.Attempt = 0; }
            state.Mode = mode;
            Vector2 target = state.Goal;
            string reason = mode;
            int attempts = mode == "Seek" ? 1 : 4;
            if (mode == "Seek" && ai.State == AIState.Attack && Hull.FindHull(target)?.Submarine is Submarine vessel)
            {
                attempts = 5;
                if (state.Attempt > 0)
                {
                    // Hull plating can block a target. Test one exterior contact per update.
                    var center = vessel.WorldPosition;
                    var borders = vessel.Borders;
                    float left = center.X + borders.Left - shape.Right - 12, right = center.X + borders.Right - shape.Left + 12;
                    float bottom = center.Y + borders.Y - borders.Height - shape.Top - 12, top = center.Y + borders.Y - shape.Bottom + 12;
                    Vector2[] contacts = [new(left,Math.Clamp(target.Y,bottom,top)),new(right,Math.Clamp(target.Y,bottom,top)),
                        new(Math.Clamp(target.X,left,right),bottom),new(Math.Clamp(target.X,left,right),top)];
                    target = contacts.OrderBy(p => Vector2.DistanceSquared(p, origin)).ElementAt(state.Attempt - 1);
                    reason = "Approach hull";
                }
            }
            else if (mode != "Seek" && state.Attempt > 0)
            {
                float turn = state.Attempt == 1 ? 0.65f : state.Attempt == 2 ? -0.65f : 0;
                target = origin + Vector2.Transform(target - origin, Matrix.CreateRotationZ(turn)) * (state.Attempt == 3 ? 0.35f : 0.7f);
            }
            route = Navigator.Find(state.Finder, ConvertUnits.ToSimUnits(origin), ConvertUnits.ToSimUnits(target), null,
                ai.MinGapSize, null, null, null, 0, null, true, reason, shape);
            state.Attempt = route.Unreachable && state.Attempt + 1 < attempts ? state.Attempt + 1 : 0;
            state.NextQuery = Timing.TotalTime + (state.Attempt == 0 ? 0.35 : Timing.Step);
            state.Route = route;
            valid = route is { Unreachable: false };
        }
        if (!valid || route == null) { return Vector2.Zero; }
        while (route.CurrentNode is WayPoint node && Vector2.DistanceSquared(origin, node.WorldPosition) < radius * radius)
        {
            if (route.NextNode is WayPoint next && node.CurrentHull == null && next.CurrentHull == null &&
                !NavigationWorld.Instance.SegmentFits(origin, next.WorldPosition, AgentShape.ForCharacter(ai))) { break; }
            if (route.NextNode == null && mode == "Seek" && Vector2.DistanceSquared(node.WorldPosition, origin) > 4)
            { return Vector2.Normalize(node.WorldPosition - origin); }
            route.SkipToNextNode();
        }
        if (route.CurrentNode == null) { return Vector2.Zero; }
        var direction = route.CurrentNode.WorldPosition - origin;
        return direction.LengthSquared() > 0.01f ? Vector2.Normalize(direction) : Vector2.Zero;
    }
}

[HarmonyPatch(typeof(SteeringManager), "DoSteeringSeek")]
internal static class SwimmingSeek
{
    static bool Prefix(SteeringManager __instance, Vector2 target, float weight, ref Vector2 __result)
    {
        if (!Swimming.Eligible(__instance, out var ai)) { return true; }
        Vector2 direction = Swimming.Guide(ai, ConvertUnits.ToDisplayUnits(target), "Seek");
        __instance.lastSeekDir = direction;
        __result = direction * weight;
        return false;
    }
}

[HarmonyPatch(typeof(SteeringManager), "DoSteeringWander")]
internal static class SwimmingWander
{
    static void Postfix(SteeringManager __instance, ref Vector2 __result)
    {
        if (!Swimming.Eligible(__instance, out var ai) || __result.LengthSquared() < 0.0001f) { return; }
        float speed = __result.Length();
        var goal = ai.Character.WorldPosition + __result / speed * Math.Max(900, ai.MinGapSize * 5);
        __result = Swimming.Guide(ai, goal, "Wander") * speed;
    }
}

[HarmonyPatch(typeof(SteeringManager), nameof(SteeringManager.SteeringManual))]
internal static class SwimmingEscape
{
    static void Prefix(SteeringManager __instance, ref Vector2 velocity)
    {
        if (!Swimming.Eligible(__instance, out var ai) || ai.State is not (AIState.Escape or AIState.Flee or AIState.Avoid)) { return; }
        float speed = velocity.Length();
        if (speed < 0.001f) { return; }
        Vector2 goal = ai.Character.WorldPosition + velocity / speed * Math.Max(1500, ai.MinGapSize * 6);
        velocity = Swimming.Guide(ai, goal, "Escape") * speed;
    }
}
