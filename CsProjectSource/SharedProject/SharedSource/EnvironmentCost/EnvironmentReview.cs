using System.Runtime.CompilerServices;
using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed class EnvironmentReview
{
    private static readonly ConditionalWeakTable<SteeringPath, EnvironmentReview> reviews = new();
    internal static void Clear() => reviews.Clear();
    private readonly Dictionary<Hull, int> versions = [];
    private EnvironmentProfile profile;
    private float? burn;
    private int combat;
    private double next, checkAlternatives;
    private float previous;
    private bool pending;

    internal bool Due(bool changed, double now) => pending || changed || now >= checkAlternatives;

    // Commit the sampled risk only once the whole suffix has been evaluated.
    internal bool Replan(bool changed, bool partial, float risk, float cost, double now, bool budget)
    {
        pending = !budget;
        if (pending) return false;
        bool periodic = checkAlternatives > 0 && now >= checkAlternatives;
        if (checkAlternatives <= now) checkAlternatives = now + 4;
        float delta = risk - previous;
        previous = risk;
        float threshold = 0.15f * Math.Max(1, cost);
        return partial ? changed && delta >= threshold : periodic || Math.Abs(delta) >= threshold;
    }

    internal static void Register(SteeringPath path, EnvironmentEvaluator? env)
    {
        if (env == null || path.Unreachable) { return; }
        var review = reviews.GetOrCreateValue(path);
        review.pending = true;
        review.burn = env.SampledBurn;
    }

    internal static RouteCost? Describe(Character actor, SteeringPath path)
    {
        if (actor.AIController?.SteeringManager is not IndoorsSteeringManager manager) { return null; }
        var policy = new QueryPolicy(manager.PathFinder, actor.Submarine, 0, 0, null, null, null,
            Navigator.Routes.TryGetValue(path, out var route) && route.Shape.Crouches, observe:false);
        return policy.Environment == null ? null : policy.Remaining(actor, path);
    }

    internal static void TryImprove(IndoorsSteeringManager manager, SteeringPath path, Vector2 goal, float width,
        Func<PathNode, bool>? start, Func<PathNode, bool>? end, Func<PathNode, bool>? filter, bool visible, float outside, RouteRecord route)
    {
        var actor = manager.character;
        if (actor?.AIController is not HumanAIController || actor.CurrentHull == null || actor.IsClimbing ||
            path.CurrentNode == null || path.Finished || path.Unreachable || manager.IsPathDirty ||
            Vector2.DistanceSquared(manager.currentTargetPos, goal) > 0.01f || !FrameBudget.Available ||
            GameMain.NetworkMember?.IsClient == true) { return; }
        var review = reviews.GetOrCreateValue(path);
        if (Timing.TotalTime < review.next) { return; }
        using var timing = new SimulationTime.Section();
        review.next = Timing.TotalTime + 0.5;
        bool crouching = route.Shape.Crouches;
        var policy = new QueryPolicy(manager.PathFinder, actor.Submarine, width, outside, start, end, filter, crouching);
        if (policy.Environment is not { } env) { return; }
        bool changed = review.pending || review.profile != env.Profile || review.combat != env.Combat.Version;
        review.profile = env.Profile;
        review.combat = env.Combat.Version;
        // Include fire encountered on alternatives, even if the selected route avoids it.
        bool checkBurn = review.burn.HasValue;
        for (int i = Math.Max(0, path.CurrentIndex); i < path.Nodes.Count; i++)
        {
            if (path.Nodes[i].CurrentHull is not Hull room) { continue; }
            var snapshot = EnvironmentCostWorld.Get(room);
            checkBurn |= snapshot.Fires.Count > 0;
            int version = HashCode.Combine(snapshot.Version, env.Unsafe(room),
                PressureCost.Risk(snapshot.Pressure,room.WorldPosition.Y,env.Profile.Protection));
            if (review.versions.GetValueOrDefault(room) != version) { changed = true; review.versions[room] = version; }
        }
        if (checkBurn)
        {
            changed |= review.burn != env.BurnMultiplier;
            review.burn = env.BurnMultiplier;
        }
        if (!review.Due(changed,Timing.TotalTime)) { return; }
        NavigationMetrics.Reviews++;
        var old = policy.Remaining(actor, path);
        if (!review.Replan(changed, route.HasContinuation, old.Environment.Total + old.Unsafe,
            old.Total, Timing.TotalTime, FrameBudget.Available)) return;
        if (route.HasContinuation)
        {
            NavigationMetrics.Replans++;
            RouteInvalidation.Discard(manager);
            return;
        }
        NavigationMetrics.Replans++;
        var alternative = Navigator.Find(manager.PathFinder, actor.SimPosition, goal, actor.Submarine, width,
            start, end, filter, outside, actor.CurrentHull, visible, "Environment", currentStairs: actor.AnimController.Stairs, currentPath: path);
        if (Navigator.BudgetExceeded(alternative) || !FrameBudget.Available)
        {
            review.pending = true;
            review.checkAlternatives = Timing.TotalTime;
            return;
        }
        if (alternative.Unreachable || alternative.CurrentNode == null ||
            !Navigator.Routes.TryGetValue(alternative, out var record) || record.BlockedDoor != null) { return; }
        var alternativePolicy = record.Shape.Crouches == crouching ? policy :
            new QueryPolicy(manager.PathFinder, actor.Submarine, width, outside, start, end, filter, record.Shape.Crouches);
        if (old.Total > 0 && alternativePolicy.Remaining(actor, alternative).Total <= old.Total * 0.85f)
        {
            manager.SetPath(goal, alternative);
            manager.findPathTimer = Math.Max(0.5f, manager.findPathTimer);
        }
    }
}
