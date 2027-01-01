using System.Diagnostics;
using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<SteeringPath,SearchBudget> interrupted = new();
    private static SteeringPath BudgetFailure(SearchBudget budget)
    {
        var failure = NoPath(budget.Failure);
        interrupted.Add(failure,budget);
        return failure;
    }
    internal static bool BudgetExceeded(SteeringPath path) => interrupted.TryGetValue(path, out _);

    // Reserve most of the budget for finding a feasible path and for
    // alternatives around hazards, rather than polishing a safe route.
    private const int RefinementFaceLimit = 128;
    internal static readonly ConditionalWeakTable<SteeringPath, RouteRecord> Routes = new();
    internal static readonly ConditionalWeakTable<SteeringPath, string> Failures = new();
    private sealed class RequestHistory { internal Vector2? Goal; internal string? Invalidation; }
    private static readonly ConditionalWeakTable<PathFinder, RequestHistory> history = new();
    internal static void Invalidated(PathFinder finder) => history.GetOrCreateValue(finder).Invalidation = "Passage or geometry changed";

    internal static void Reset() { Routes.Clear(); Failures.Clear(); suspended.Clear(); history.Clear(); }

    internal static SteeringPath Find(PathFinder finder, Vector2 start, Vector2 end, Submarine? host, float gapWidth,
        Func<PathNode, bool>? startFilter, Func<PathNode, bool>? endFilter, Func<PathNode, bool>? nodeFilter,
        float outsidePenalty, Hull? startHull, bool visibility, string reason, AgentShape? overrideShape = null,
        Structure? currentStairs = null, SteeringPath? currentPath = null, bool localSwimProbe = false,
        bool allowSegments = false)
    {
        using var timing = new SimulationTime.Section();
        FrameBudget.StartQuery();
        long time = Stopwatch.GetTimestamp();
        bool meshReady = NavigationWorld.Instance.Frozen;
        var offset = host?.Position ?? Vector2.Zero;
        var a = ConvertUnits.ToDisplayUnits(start) + offset;
        var b = ConvertUnits.ToDisplayUnits(end) + offset;
        var shape = overrideShape ?? Shape(finder, gapWidth, host ?? startHull?.Submarine, a, b);
        using var budget = new SearchBudget(shape.Character,localSwimProbe);
        var previous = history.GetOrCreateValue(finder);
        string cause = previous.Invalidation ?? (previous.Goal is not Vector2 old ? "New route" :
            Vector2.DistanceSquared(old, b) > 16 ? "Target moved" : "Route refresh");
        previous.Goal = b; previous.Invalidation = null;
        string description = $"{cause} ({reason})";
        // Pursuit supplies a start-side filter. Keep evaluating it during
        // projection, but don't send an indoor climber on a partial sea route.
        bool standard = overrideShape == null &&
            endFilter == null && nodeFilter == null &&
            (startFilter == null || startFilter.Target is IndoorsSteeringManager manager &&
                manager.character == shape.Actor && startFilter == manager.IsStartNodeOnCharactersSide);
        bool petInside = standard && PetNavigation.Applies(shape.Actor,host);
        if (petInside || standard && PetNavigation.Pursuing(shape.Actor,host))
        {
            shape = shape with { PetInterior = petInside, PetDrop = !shape.Climb && b.Y < a.Y &&
                Hull.FindHull(b) is { } goalHull && goalHull.Submarine == host && goalHull != shape.Actor!.CurrentHull };
        }
        SteeringRequest? request = allowSegments && !petInside && shape.Actor != null && !localSwimProbe
            ? new(finder, shape, host, end, gapWidth, outsidePenalty, visibility, startFilter, endFilter,
                nodeFilter, finder.GetNodePenalty, finder.GetSingleNodePenalty, finder.ApplyPenaltyToOutsideNodes,
                CrewDestination.For(shape,b)?.Target)
            : null;
        bool resumedWall = false;
        SteeringPath path;
        // A door retry can still need the standing policy after the crouch
        // search. Keep one independent policy per posture within this Find.
        var upright = new QueryPolicy(finder, host, Math.Max(gapWidth, shape.Character ? shape.Right - shape.Left : 0),
            outsidePenalty, startFilter, endFilter, nodeFilter, budget:budget);
        QueryPolicy policy = upright;
        QueryPolicy? lowPass = null;
        QueryPolicy CrouchPolicy(AgentShape low)
        {
            float width = Math.Max(gapWidth, low.Right - low.Left);
            if (lowPass == null || lowPass.GapWidth != width)
            {
                lowPass = new(finder, host, width, outsidePenalty, startFilter, endFilter, nodeFilter,
                    crouching:true, budget:budget);
            }
            else { lowPass.Restart(); }
            return lowPass;
        }

        // Try standing and crouching without platform drops before admitting
        // ordinary drops, then forced ones. All passes share the same budget.
        bool RetryWithDrops(SteeringPath result)
        {
            if (budget.DeferredDrops == DropAllowance.None || budget.Exhausted) { return false; }
            if (!result.Unreachable && !(allowSegments && NavigationSettings.ClearObstacles &&
                Routes.TryGetValue(result,out var approach) && approach.BlockedDoor != null)) { return false; }
            budget.AllowedDrops = budget.DeferredDrops;
            budget.DeferredDrops = DropAllowance.None;
            string label = budget.AllowedDrops == DropAllowance.Forced ? "Forced drop" : "Platform drop";
            description = $"[{label}] {cause} ({reason})";
            upright.Restart();
            policy = upright;
            return true;
        }
        do
        {
            if (shape.Vessel != null && host == null && Level.Loaded is Level level &&
                finder.GetNodePenalty?.Target is Steering { navigateTactically: false } helm &&
                end == ConvertUnits.ToSimUnits(helm.LevelEndSelected ? level.EndExitPosition : level.StartExitPosition))
            {
                var exit = helm.LevelEndSelected ? level.EndExitPosition : level.StartExitPosition;
                path = SearchHelmExit(a, exit, level, shape, policy, visibility, description);
            }
            else if (NavigationSettings.Crew && endFilter != null && shape.Actor?.AIController is HumanAIController human &&
                human.ObjectiveManager.GetActiveObjective() is AIObjectiveGoTo { Target: Gap leak } approach &&
                leak.ConnectedWall != null && Vector2.DistanceSquared(leak.WorldPosition, b) < 4)
            {
                // A standing search can exhaust the entire budget looking for a way
                // around a low repair point. Share the remaining faces with the retry.
                // A refresh while swimming indoors can still need a crouched walk
                // after leaving the water. Submerged edges retain full swim clearance.
                var crouching = !shape.Actor.AnimController.InWater || shape.Actor.CurrentHull != null
                    ? shape.Crouching() : null;
                budget.ReserveForCrouch = crouching.HasValue;
                path = SearchLeak(leak, approach.CloseEnough, a, b, shape, startHull, policy, visibility,
                    description, currentStairs, currentPath);
                budget.ReserveForCrouch = false;
                if (path.Unreachable && !budget.Exhausted && crouching is AgentShape low)
                {
                    var lowPolicy = CrouchPolicy(low);
                    var lowPath = SearchLeak(leak, approach.CloseEnough, a, b, low, startHull, lowPolicy, visibility,
                        $"[Crouch] {description}", currentStairs, currentPath);
                    if (!lowPath.Unreachable) { path = lowPath; policy = lowPolicy; }
                }
            }
            else
            {
                policy.AllowSegments = allowSegments && shape.Actor?.AIController is HumanAIController;
                if (request is { } steering && currentPath != null &&
                    suspended.TryGetValue(currentPath,out var prior) && prior.Wall != null &&
                    TakeSearch(currentPath,steering,a,policy) is { Wall: { } wall } savedWall)
                {
                    resumedWall = true;
                    path = wall.Search(a,b,shape,policy,description,steering,savedWall)
                        ?? NoPath("Cannot reach the current obstacle");
                    break;
                }
                // A retry may be the search that ran out of faces. Replaying
                // standing first could spend every subsequent slice on it.
                if (request is { } active && currentPath != null &&
                    suspended.TryGetValue(currentPath,out var pendingSearch) && pendingSearch.Crouching &&
                    shape.Crouching() is AgentShape low && shape.Actor?.AnimController.InWater == false)
                {
                    var lowPolicy = CrouchPolicy(low);
                    var lowRequest = active with { Shape = low };
                    if (TakeSearch(currentPath,lowRequest,a,lowPolicy) is { } saved)
                    {
                        var home = shape.Actor.CurrentHull?.Submarine ?? shape.Actor.Submarine;
                        string label = $"[Crouch] {description}";
                        path = SearchCorridor(a,b,low,lowPolicy,label,home,
                            saved.Source,saved.Target,saved.ApproachDoors,request:lowRequest,resume:saved);
                        if (path.Unreachable && !saved.ApproachDoors && lowPolicy.CanApproachBlockedDoors)
                        {
                            // Standing deferred its door pass until crouching had
                            // been ruled out. Reproject from the actor's live side.
                            if (saved.RetryStandingDoors)
                            {
                                var from = Endpoint(a,shape,startHull,policy,true,visibility,currentStairs,currentPath,home);
                                var to = Endpoint(b,shape,null,policy,false,visibility,preferred:home);
                                if (from.Face != null && to.Face != null)
                                {
                                    var retryDoor = new DoorRetry(home,(from.Face,from.Point),(to.Face,to.Point));
                                    path = retryDoor.TryApproach(a,b,shape,policy,description,path,active);
                                    if (!path.Unreachable) { continue; }
                                }
                            }
                            var retryLow = new DoorRetry(home,saved.Source,saved.Target);
                            path = retryLow.TryApproach(a,b,low,lowPolicy,label,path,lowRequest);
                        }
                        if (!path.Unreachable) { policy = lowPolicy; }
                        continue;
                    }
                }
                path = Search(a, b, shape, startHull, policy, visibility, description, currentStairs, currentPath,
                    overrideShape?.Actor?.AIController is EnemyAIController && !policy.HasCallbacks, out var retry,
                    deferDoors: nodeFilter == null && shape.CanCrouch && shape.Actor is { AnimController.InWater: false },
                    request:request);
                // The isolated branch already tried the current obstruction
                // with validated endpoints. Do not retry with another posture.
                if (policy.IsolatedDestination) { break; }
                Routes.TryGetValue(path, out var standing);
                bool fallback = path.Unreachable || standing?.BlockedDoor != null;
                // Linked hulls can be subdivisions of one room separated by a low beam.
                // Compare postures only if the standing route leaves that pair.
                bool detour = standing is { HasContinuation: false, RegionCount: > 2 } &&
                    policy.EstimatesTravelTime && shape.Actor?.AIController is HumanAIController;
                if (!budget.Exhausted && (fallback || detour) &&
                    shape.Actor is { AnimController.InWater: false } && shape.Crouching() is AgentShape crouched &&
                    Hull.FindHull(a, startHull) is { Submarine: Submarine vessel } origin &&
                    Hull.FindHull(b) is { } destination && destination.Submarine == vessel &&
                    (fallback || origin.linkedTo.Contains(destination)))
                {
                    var crouchPolicy = CrouchPolicy(crouched);
                    string lowReason = $"[Crouch] {description}";
                    SteeringRequest? lowRequest = path.Unreachable && request is { } live
                        ? live with { Shape = crouched } : null;
                    var crouchPath = Search(a, b, crouched, startHull, crouchPolicy, visibility, lowReason,
                        currentStairs, currentPath, false, out var lowRetry, deferDoors: nodeFilter == null,
                        request:lowRequest);
                    // A complete crouching path always wins over stopping at a door.
                    // If both postures failed, still prefer the standing approach.
                    if (Routes.TryGetValue(crouchPath,out var route) && route.BlockedDoor == null &&
                        (!route.HasContinuation || path.Unreachable) && (fallback || route.TravelCost < standing!.TravelCost) &&
                        !route.BrokenFooting(crouchPath))
                    {
                        if (retry.HasValue && suspended.TryGetValue(crouchPath,out var pendingLow))
                        { pendingLow.RetryStandingDoors = true; }
                        path = crouchPath;
                        policy = crouchPolicy;
                    }
                    else if (fallback)
                    {
                        if (retry is { } standingRetry)
                        { path = standingRetry.TryApproach(a,b,shape,policy,description,path,request); }
                        if (path.Unreachable)
                        {
                            if (lowRetry is { } crouchingRetry)
                            { crouchPath = crouchingRetry.TryApproach(a,b,crouched,crouchPolicy,lowReason,crouchPath,lowRequest); }
                            if (!crouchPath.Unreachable) { path = crouchPath; policy = crouchPolicy; }
                        }
                    }
                }
                else if (retry is { } pending) { path = pending.TryApproach(a,b,shape,policy,description,path,request); }
            }
        } while (RetryWithDrops(path));
        // Only the live steering request may substitute an approach for a
        // failed route. A feasibility query must not promise a future breach.
        if (path.Unreachable && !resumedWall && !policy.IsolatedDestination && request.HasValue && CanClearObstacle(shape,policy))
        {
            // The exterior probe checks its own destination and crossing directly.
            if (shape.Actor!.Submarine == null && Hull.FindHull(b) == null)
            { path = ApproachExterior(a,b,shape,policy,description) ?? path; }
            else if (!policy.MissingDestination && !budget.Exhausted && ActiveMoveTarget(shape,b) is { } goal)
            { path = ApproachWall(a,b,shape,policy,visibility,description,request.Value,goal.Target) ?? path; }
        }
        if (path.Unreachable && budget.Exhausted)
        {
            path = BudgetFailure(budget);
        }
        if (Routes.TryGetValue(path, out var record))
        {
            if (record.BrokenFooting(path)) { path = NoPath("Broken uphill footing without clearance to drop"); }
            else
            {
                if (petInside || shape.PetDrop) { PetNavigation.PrepareLadders(path); }
                record.SetActions(path, finder.GetNodePenalty?.Target as IndoorsSteeringManager, policy);
                EnvironmentReview.Register(path,policy.Environment);
            }
        }
        if (allowSegments && standard && shape.Actor?.AIController is EnemyAIController enemy &&
            enemy.PathSteering?.PathFinder == finder)
        {
            CreatureRetry.Observe(enemy.PathSteering,end,gapWidth,outsidePenalty,visibility,startFilter,path,budget);
        }
        double elapsed = Stopwatch.GetElapsedTime(time).TotalMilliseconds;
        NavigationMetrics.RecordQuery(meshReady, shape.Actor?.AIController is HumanAIController, elapsed);
        return path;
    }

    private static SteeringPath NoPath(string reason)
    {
        var result = new SteeringPath(true);
        Failures.Add(result, $"[Abandoned] {reason}");
        return result;
    }
}
