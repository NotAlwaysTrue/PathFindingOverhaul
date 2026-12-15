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
    private bool watchAlternatives;

    internal static void Register(SteeringPath path, EnvironmentEvaluator? env)
    {
        if (env == null || path.Unreachable) { return; }
        var review = reviews.GetOrCreateValue(path);
        review.watchAlternatives = env.SawHazard || env.Combat.Known.Count > 0;
        review.burn = env.SampledBurn;
    }

    internal static RouteCost? Describe(Character actor, SteeringPath path)
    {
        if (actor.AIController?.SteeringManager is not IndoorsSteeringManager manager) { return null; }
        var policy = new QueryPolicy(manager.PathFinder, actor.Submarine, 0, 0, null, null, null,
            Navigator.Routes.TryGetValue(path, out var route) && route.Shape.Crouches);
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
        bool initial = review.profile.Actor == null;
        bool changed = review.profile != env.Profile || review.combat != env.Combat.Version;
        review.profile = env.Profile;
        review.combat = env.Combat.Version;
        // Include fire encountered on alternatives, even if the selected route avoids it.
        bool checkBurn = review.burn.HasValue;
        for (int i = Math.Max(0, path.CurrentIndex); i < path.Nodes.Count; i++)
        {
            if (path.Nodes[i].CurrentHull is not Hull room) { continue; }
            var snapshot = EnvironmentCostWorld.Get(room);
            checkBurn |= snapshot.Fires.Count > 0;
            int version = snapshot.Version;
            if (review.versions.GetValueOrDefault(room) != version) { changed = true; review.versions[room] = version; }
        }
        if (checkBurn)
        {
            changed |= review.burn != env.BurnMultiplier;
            review.burn = env.BurnMultiplier;
        }
        if (!changed && (!review.watchAlternatives || Timing.TotalTime < review.checkAlternatives)) { return; }
        NavigationMetrics.Reviews++;
        var old = policy.Remaining(actor, path);
        review.watchAlternatives |= old.Environment.Total > 0;
        bool periodic = Timing.TotalTime >= review.checkAlternatives;
        if (initial || periodic) { review.checkAlternatives = Timing.TotalTime + 4; }
        float delta = old.Environment.Total - review.previous;
        review.previous = old.Environment.Total;
        if (initial || !FrameBudget.Available) { return; }
        float threshold = 0.15f * Math.Max(1, old.Total);
        if (route.HasContinuation)
        {
            // A full alternative has a different destination from this leg.
            // Replan on increased exposure instead of comparing unequal costs.
            if (changed && delta >= threshold)
            {
                NavigationMetrics.Replans++;
                RouteInvalidation.Discard(manager);
            }
            return;
        }
        if (!periodic && Math.Abs(delta) < threshold) { return; }
        NavigationMetrics.Replans++;
        var alternative = Navigator.Find(manager.PathFinder, actor.SimPosition, goal, actor.Submarine, width,
            start, end, filter, outside, actor.CurrentHull, visible, "Environment", currentStairs: actor.AnimController.Stairs, currentPath: path);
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
