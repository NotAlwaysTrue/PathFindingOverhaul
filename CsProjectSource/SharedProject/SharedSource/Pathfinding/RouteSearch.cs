using Barotrauma;
using Barotrauma.Items.Components;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    private readonly record struct DoorRetry(Submarine? Home, (Face Face, Vector2 Point) Source, (Face Face, Vector2 Point) Target)
    {
        internal SteeringPath TryApproach(Vector2 start, Vector2 end, AgentShape shape, QueryPolicy policy,
            string reason, SteeringPath failure, SteeringRequest? request)
        {
            if (!request.HasValue) { return failure; }
            var path = SearchCorridor(start,end,shape,policy,reason,Home,Source,Target,approachBlockedDoors:true,request:request);
            return Routes.TryGetValue(path,out var route) && (route.BlockedDoor != null || route.HasContinuation) ? path : failure;
        }
    }

    private static SteeringPath Search(Vector2 start, Vector2 end, AgentShape shape, Hull? startHull, QueryPolicy policy, bool visibility, string reason,
        Structure? currentStairs, SteeringPath? currentPath, bool directSwim, out DoorRetry? retry, Hull? workRoom = null,
        float reach = float.PositiveInfinity, (Face Face, Vector2 Point)? dockingSource = null, bool deferDoors = false,
        WeldingPosition? welding = null, SteeringRequest? request = null)
    {
        retry = null;
        if (policy.Budget.Exhausted) { return NoPath(policy.Budget.Failure); }
        var home = shape.Actor?.CurrentHull?.Submarine ?? shape.Actor?.Submarine;
        var hint = startHull ?? shape.Actor?.CurrentHull;
        var resume = request is { } live && currentPath != null ? TakeSearch(currentPath, live, start, policy) : null;
        if (resume == null && dockingSource == null && shape.Character && Hull.FindHull(start, hint) is Hull origin &&
            NavigationWorld.Instance.IsDockingPassage(origin))
        { return SearchDockingExit(origin); }
        var source = resume?.Source ?? dockingSource ?? Endpoint(start, shape, hint, policy, true, visibility, currentStairs, currentPath,home);
        var target = resume?.Target ?? (welding is { } spot ? (Face: (Face?)spot.Face, Point: spot.Point) :
            Endpoint(end, shape, null, policy, false, visibility, preferred:home, workRoom:workRoom, reach:reach));
        if (source.Face == null) { return NoPath("No visible traversable start for this agent or start filter"); }
        // An exterior door's center can be just beyond the room and inside the
        // hull plating. Repair from the adjoining room, without routing through
        // the door or relaxing the caller's visibility and interaction checks.
        if (NavigationSettings.Crew && target.Face == null && workRoom == null && home != null &&
            shape.Actor?.AIController is HumanAIController human &&
            human.ObjectiveManager.GetActiveObjective() is AIObjectiveGoTo { Target: Item item } approach &&
            item.Submarine == home && Vector2.DistanceSquared(item.WorldPosition,end) < 4 &&
            item.GetComponent<Door>()?.LinkedGap is { IsRoomToRoom: false } opening &&
            human.ObjectiveManager.GetFirstActiveObjective<AIObjectiveRepairItem>()?.Item == item &&
            opening.linkedTo.OfType<Hull>().FirstOrDefault(h => h.Submarine == home) is Hull room)
        {
            target = Endpoint(end,shape,null,policy,false,visibility,preferred:home,workRoom:room,reach:approach.CloseEnough);
        }
        // Actor projections already ignore structural reachability. A retry
        // through a locked door cannot create a missing interaction stance.
        if (target.Face == null)
        {
            if (shape.Actor != null && workRoom == null) { policy.MissingDestination = true; }
            return NoPath("No visible traversable destination for this agent or end filter");
        }
        bool approachDoors;
        if (shape.Actor != null && workRoom == null && dockingSource == null &&
            NavigationWorld.Instance.IsolatedDestination(source.Face,target.Face,shape))
        {
            policy.IsolatedDestination = true;
            if (!policy.AllowSegments || request is not { } steering || !CanClearObstacle(shape,policy) ||
                ActiveMoveTarget(shape,end) is not { } goal)
            { return NoPath("Destination isolated from the current room"); }
            if (resume == null &&
                ApproachWall(start,end,shape,policy,visibility,reason,steering,goal.Target,source,target) is { } approachPath)
            { return approachPath; }
            // A closed door can be the first barrier even when a later
            // wall isolates the destination from the entire room graph.
            approachDoors = true;
        }
        else
        {
            approachDoors = request.HasValue && (resume?.ApproachDoors ?? (target.Face.Region != source.Face.Region &&
                policy.CanApproachBlockedDoors && NavigationWorld.Instance.IsSealedByDoors(target.Face.Region,shape,policy.GapWidth)));
        }
        if (approachDoors)
        {
            return SearchCorridor(start, end, shape, policy, reason, home, (source.Face, source.Point),
                (target.Face, target.Point), approachBlockedDoors:true, request:request, resume:resume);
        }
        var path = resume != null
            ? SearchCorridor(start,end,shape,policy,reason,home,resume.Source,resume.Target,request:request,resume:resume)
            : SearchRoute(start, end, shape, policy, reason, directSwim, home,
                (source.Face, source.Point), (target.Face, target.Point), request);
        if (!request.HasValue || !path.Unreachable || !policy.CanApproachBlockedDoors) { return path; }
        var fallback = new DoorRetry(home,(source.Face,source.Point),(target.Face,target.Point));
        if (deferDoors) { retry = fallback; return path; }
        return fallback.TryApproach(start,end,shape,policy,reason,path,request);

        SteeringPath SearchDockingExit(Hull origin)
        {
            // All hatch candidates must be priced to the same destination.
            policy.AllowSegments = false;
            SteeringPath? best = null, approach = null;
            foreach (var exit in NavigationWorld.Instance.DockingExits(origin, shape, policy.GapWidth))
            {
                if (policy.Budget.Exhausted) { break; }
                var anchor = exit.Anchor;
                var region = anchor.Face.Region;
                var portal = region.ToWorld(anchor.Portal);
                var landing = region.ToWorld(anchor.Point);
                if (region.Blocked(landing,landing,shape,anchor.Face.Mode) ||
                    !policy.Endpoint(anchor.Face, landing, first: true)) { continue; }
                var approachPoint = exit.Middle?.WorldPosition ?? start;
                float extra = policy.MinimumTravelCost(start, approachPoint) + policy.MinimumTravelCost(approachPoint, portal);
                bool blocked = !NavigationWorld.Usable(exit.Hatch, policy.GapWidth, shape) ||
                    !float.IsFinite(policy.Step(new(region, approachPoint), new(region, portal, exit.Hatch),
                        new RoutePoint(region, exit.Approach.WorldPosition)));
                if (blocked && (!request.HasValue || !policy.CanApproachBlockedDoors || exit.Hatch.ConnectedDoor is not { CanBeTraversed: false } door ||
                    ObstacleSteering.AlreadyTried(shape.Actor,door.Item))) { continue; }
                var path = blocked ? new SteeringPath() :
                    Search(landing, end, shape, region.Key.Hull, policy, visibility, reason, null, null,
                        directSwim, out _, workRoom, reach, (anchor.Face, landing), welding: welding);
                if (path.Unreachable) { continue; }
                path.Cost += extra;
                Routes.TryGetValue(path, out var route);
                bool stopsAtDoor = blocked || route?.BlockedDoor != null;
                var previous = stopsAtDoor ? approach : best;
                if (previous != null && path.Cost >= previous.Cost) { continue; }

                var hatch = PathViews.Location(portal, exit.Approach.Submarine, exit.Approach);
                hatch.ConnectedGap = blocked ? null : exit.Hatch;
                hatch.Ladders = region.LadderAt(anchor.Point) ?? path.Nodes.FirstOrDefault()?.Ladders;
                if (path.Nodes.FirstOrDefault() is WayPoint next) { Link(hatch, next); }
                path.Nodes.Insert(0, hatch);
                if (exit.Middle is Gap middle)
                {
                    var transition = PathViews.Location(approachPoint, exit.Approach.Submarine, exit.Approach);
                    transition.ConnectedGap = middle;
                    Link(transition, hatch);
                    path.Nodes.Insert(0, transition);
                }
                if (route == null)
                {
                    route = new(shape, [region], [], $"[Docking] {reason}", exit.Hatch.ConnectedDoor);
                    Routes.Add(path, route);
                }
                route.AddDockingExit(origin, exit, blocked);
                if (stopsAtDoor) { approach = path; }
                else { best = path; }
            }
            return best ?? approach ?? NoPath("No reachable hatch from the docking passage");
        }
    }

    private static SteeringPath SearchRoute(Vector2 start, Vector2 end, AgentShape shape, QueryPolicy policy, string reason,
        bool directSwim, Submarine? home, (Face Face, Vector2 Point) source, (Face Face, Vector2 Point) target,
        SteeringRequest? request = null)
    {
        RoutePoint src = new(source.Face.Region, source.Point), dst = new(target.Face.Region, target.Point);
        SteeringPath? direct = null;
        if (src.Region == dst.Region && src.Region.Key.Hull is Hull room && policy.CanTryShortcut)
        {
            if (!src.Region.Blocked(src.World,dst.World,shape))
            {
                float cost = policy.DirectCost(src,dst);
                if (float.IsFinite(cost))
                {
                    direct = Straight(cost,[src.Region],shape,src,dst);
                    if (cost <= policy.MinimumTravelCost(src.World,dst.World)) { return direct; }
                }
            }
            // A low ceiling can split a single walking triangle for a standing actor.
            // Bound the standing search with a feasible crouch, before it exhausts
            // the vessel and the ocean looking for a detour or a blocked door.
            else if (!shape.Crouches && shape.Actor is { AnimController.InWater: false } &&
                room.WaterVolume <= 0 && room.Submarine != null && NavigationWorld.Instance.Frozen &&
                source.Face.Mode == NavAction.Walk && target.Face.Mode == NavAction.Walk &&
                shape.Crouching() is AgentShape low)
            {
                var world = NavigationWorld.Instance;
                var layer = world.Geometry(src.Region.Key,low);
                // With an explicit end predicate only try the original points.
                // If either needs projection, defer to the full crouched search.
                var shift = policy.HasEndFilter ? Vector2.Zero : Vector2.UnitY * (low.WalkOffset - shape.WalkOffset);
                float tolerance = policy.HasEndFilter ? 0 : 1;
                // Under a beam the standing projection can land behind the actor.
                // A crouched collider is already at the lower support height.
                bool crouchedStart = !policy.HasEndFilter && shape.Actor.AnimController.ColliderIndex == 1 &&
                    shape.Actor.CurrentHull == room && Vector2.DistanceSquared(shape.Actor.WorldPosition,start) <= 4;
                var entry = layer.Project(crouchedStart ? start : src.World + shift,tolerance);
                RoutePoint a = new(layer,crouchedStart ? entry.Point : src.World + shift), b = new(layer,dst.World + shift);
                if ((!policy.HasEndFilter || src.World == start && dst.World == end) &&
                    entry.Face is { Mode: NavAction.Walk } first && first.Allows(low) &&
                    !layer.Blocked(a.World,b.World,low) &&
                    layer.Project(b.World,tolerance).Face is { Mode: NavAction.Walk } last && last.Allows(low))
                {
                    float cost = policy.DirectCrouchCost(a,b);
                    if (float.IsFinite(cost)) { direct = Straight(cost,[layer],low,a,b); }
                }
            }
        }
        if ((directSwim || policy.DistanceOnly) && src.Region.Key.IsOcean && dst.Region.Key.IsOcean)
        {
            var tiles = new List<Region> { src.Region };
            if (NavigationWorld.Instance.SegmentFits(src.World,dst.World,shape,tiles))
            {
                float cost = policy.Step(src,dst);
                if (float.IsFinite(cost)) { return Straight(cost, tiles.Append(dst.Region).Distinct().ToArray(),shape,src,dst); }
            }
        }
        if (source.Face.Mode == NavAction.Walk && target.Face.Mode == NavAction.Walk &&
            HatchTurn(src,dst,shape,policy,reason) is { } turn) { return turn; }
        return SearchCorridor(start, end, shape, policy, reason, home, source, target, direct:direct, request:request);

        SteeringPath Straight(float length, Region[] regions, AgentShape posture, RoutePoint first, RoutePoint last)
        {
            var path = new SteeringPath { Cost = length };
            Add(path,first.Region,first.World);
            AddDescent(path,last.Region,last.World,posture);
            string label = posture.Crouches && !shape.Crouches ? $"[Crouch] {reason}" : reason;
            Routes.Add(path,new(posture,regions,[],$"[Direct] {label}") { TravelCost = length });
            return path;
        }
    }
}
