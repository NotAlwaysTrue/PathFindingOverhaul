using System.Runtime.InteropServices;
using Barotrauma;
using Barotrauma.Items.Components;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    private static SteeringPath SearchCorridor(Vector2 start, Vector2 end, AgentShape shape, QueryPolicy policy, string reason,
        Submarine? home, (Face Face, Vector2 Point) source, (Face Face, Vector2 Point) target,
        bool approachBlockedDoors = false, SteeringPath? direct = null, SteeringRequest? request = null,
        SuspendedSearch? resume = null)
    {
        RoutePoint src = new(source.Face.Region, source.Point), dst = new(target.Face.Region, target.Point);
        bool aquatic = shape.Character && !shape.Walk && !shape.Climb;
        static bool Wet(RoutePoint point) =>
            point.Region.Key.Hull == null || QueryPolicy.BelowWater(point.Region,point.World);
        if (aquatic && (!Wet(src) || !Wet(dst))) return NoPath("Swimmer endpoint above the current waterline");
        var budget = policy.Budget;
        // A live auxiliary leg can start exactly on the slice boundary. Seed
        // its queue so the next tick starts here, without replaying earlier legs.
        if (budget.Exhausted && (direct != null || !request.HasValue)) { return direct ?? NoPath(budget.Failure); }
        // Price cuttable stacks alongside ordinary routes, before a failed
        // search can exhaust the face budget. Only clipping sees this shape.
        bool canClear = (policy.AllowSegments || approachBlockedDoors) && CanClearObstacle(shape,policy);
        var passageShape = shape with { PlanStackCuts = policy.AllowSegments && canClear };
        bool checkCrew = request is { GoalEntity: not null } && resume?.Wall == null &&
            dst.Region.Key.Hull != null && shape.Walk;
        var crewGoal = checkCrew ? CrewDestination.For(shape,end) : null;
        var obstacleGoal = request.HasValue && canClear
            ? (checkCrew ? crewGoal?.Target : ActiveMoveTarget(shape,end)?.Target) : null;
        // Use the same clearance on the final segment as on the landing.
        // In particular a drained Walk | Swim deck can require crouching.
        var landingMode = crewGoal.HasValue
            ? dst.Region.DestinationMode(target.Face,target.Point,shape,policy) : target.Face.Mode;
        int finish = -1;
        var bestFinish = direct == null ? SearchCost.Infinity : new SearchCost(direct.Cost);
        var targetFrame = dst.Region.Key.Frame;
        bool preferVessel = home != null && src.Region.Key.Frame == home && targetFrame != null && (targetFrame == home || home.IsConnectedTo(targetFrame));
        var corridor = preferVessel ? null : resume?.Corridor ?? NavigationWorld.Instance.Corridor(src.Region.Key,dst.Region.Key,shape,policy.GapWidth,start,end,
            ignoreDoorAccess:approachBlockedDoors);
        if (!preferVessel && corridor == null) { return direct ?? NoPath("Disconnected rooms or sea tiles"); }
        using var buffers = resume?.Buffers ?? SearchBuffers.Rent();
        if (resume == null && preferVessel && targetFrame == home && NavigationWorld.Instance.Frozen && shape.Character &&
            src.Region != dst.Region && policy.EstimatesTravelTime)
        { buffers.PreferRooms(src.Region,dst,policy,shape,approachBlockedDoors); }
        bool guided = buffers.Preferred.Count > 0;
        const int roomsPerSegment = 4;
        bool canSegment = policy.AllowSegments && !approachBlockedDoors &&
            buffers.Preferred.Count >= roomsPerSegment + 3;
        // The room guide estimates the number of door checks. Allocate only
        // on the first native check and keep the results local to this query.
        policy.ExpectedDoors = canSegment ? roomsPerSegment : Math.Min(buffers.Preferred.Count,64);
        bool partial = false;
        var open = buffers.Open;
        var alternatives = buffers.Alternatives;
        bool indoorPursuit = !shape.PetInterior && src.Region.Key.Hull?.Submarine == home &&
            dst.Region.Key.Hull?.Submarine == home && home != null &&
            PetNavigation.Pursuing(shape.Actor,home) && !Wet(src) && !Wet(dst);
        var best = buffers.Best;
        var visits = buffers.Visits;
        if (resume == null)
        {
            visits.Add(new(source.Face, src, default, -1, -1));
            buffers.Labels.Add((source.Face,src.World,src.Gap),0);
            best.Add(default);
            open.Enqueue(0,new(policy.MinimumTravelCost(source.Point,target.Point)));
        }
        var crossings = buffers.Ranges;
        // Real airlock detours involve expensive exterior sweeps. Share
        // that work across live steering ticks. Synchronous callers and
        // ordinary indoor paths retain their existing budgets.
        const int exteriorSlice = 48;
        bool sliceExterior = request.HasValue && shape.Actor?.AIController is EnemyAIController &&
            home != null && src.Region.Key.Hull?.Submarine == home && dst.Region.Key.Hull?.Submarine == home;
        int sliceEnd = crossings.Count + exteriorSlice;
        // Exits are fully materialized for one face before the next expansion.
        var parts = buffers.Parts;
        var equipment = buffers.Lines;
        var access = NavigationWorld.Instance.DockingAccess(shape);
        var incoming = dst.Region.IncomingFaces;
        bool checkEntries = incoming != null && src.Region == dst.Region && policy.CanBoundEntries &&
            NavigationWorld.Instance.HasOnlyBakedEntrances(dst.Region);
        var entryBound = SearchCost.Infinity;
        bool paused = false;
        int nearest = resume?.Nearest ?? 0;
        float distance = Vector2.DistanceSquared(visits[nearest].Node.World,end);
        Explore(open, true);
        // The guide is only an ordering hint. Restore ordinary A* priorities
        // before comparing any remaining detours with the first complete path.
        if (!paused && guided && !RefinementComplete())
        {
            while (open.TryDequeue(out int index, out _))
            {
                var v = visits[index];
                alternatives.Enqueue(index,v.G + buffers.Bounds[v.Exit].Remaining);
            }
        }
        // Resume at the exits from the proposed corridor while they can improve the route.
        if (!paused && !RefinementComplete()) { Explore(alternatives, false); }
        // The ordinary alternatives include perfectly good detours through
        // other rooms. Only defer the first actual crossing out of the boat.
        if (!paused && finish < 0 && direct == null && buffers.Outside.Count > 0)
        {
            var entrances = PetNavigation.Returns(dst.Region.Key.Hull!,shape,policy.GapWidth);
            buffers.SearchingOutside = true;
            while (buffers.Outside.TryDequeue(out int index, out var priority))
            {
                var departure = visits[visits[index].Parent].Face.Region;
                if (entrances == null || PetNavigation.HasReturn(entrances,departure,buffers.Exits[visits[index].Exit].Gap,shape))
                { alternatives.Enqueue(index,priority); }
            }
            Explore(alternatives,false);
        }
        // A return through another hatch normally stays on the hull mesh.
        // Visiting distant moving ice first makes that local search stale
        // on every tick. Keep the ocean frontier for genuine obstructions.
        if (!paused && finish < 0 && direct == null && buffers.Ocean.Count > 0)
        {
            buffers.SearchingOcean = true;
            while (buffers.Ocean.TryDequeue(out int index, out var priority))
            { alternatives.Enqueue(index,priority); }
            Explore(alternatives,false);
        }

        bool RefinementComplete() => partial || finish >= 0 && obstacleGoal != null && visits[finish].BlockedDoor != null ||
            guided && finish >= 0 && bestFinish.Doors == 0 && crossings.Count >= RefinementFaceLimit &&
            !approachBlockedDoors && policy.PlainInterior &&
            resume?.SawHazard != true && !policy.SawHazard && policy.Environment is not { Combat.Known.Count: > 0 };

        // End on a verified walking step inside a room. Never split a hatch,
        // ladder, drop or stair transition. Leave at least two rooms for the
        // final leg, whose endpoint still has to pass the caller's end filter.
        bool CanHandOff(in Visit visit)
        {
            var point = visit.Node;
            var room = point.Region;
            if (visit.Parent < 0 || visit.Face.Mode != NavAction.Walk || point.Gap != null ||
                resume?.SawHazard == true || policy.SawHazard ||
                !buffers.Preferred.TryGetValue(room,out var guide) || guide.Index < roomsPerSegment ||
                guide.Index >= buffers.Preferred.Count - 2 || visits[visit.Parent].Node.Region != room ||
                buffers.Exits[visit.Exit].Action || QueryPolicy.BelowWater(room,point.World) ||
                Vector2.DistanceSquared(src.World,point.World) < 400 * 400) { return false; }
            var local = room.ToLocal(point.World);
            return room.LadderAt(local) == null && room.StairsAt(local) == null;
        }

        void ClearCrossings(Face face, Region.ClearBox clear, AgentShape shape)
        {
            buffers.Clipped.Clear();
            var world = NavigationWorld.Instance;
            if (face.Region.Platforms != null) { world.AddSwimCrossings(face,shape,buffers.Clipped); }
            int overhang = shape.GroundedHalfSize.X - shape.GroundedHalfSize.Y;
            // Keep the normal ordering of live platform drops ahead of baked
            // exits without allocating the full dynamic crossing iterator.
            if (!face.Region.Obsolete && face.StaticExits is { } local &&
                world.HasOnlyBakedExits(face,shape))
            {
                if (face.Region.Platforms != null && face.Region.Drops.TryGetValue(face,out var drops))
                {
                    foreach (var drop in drops)
                    {
                        if (NavigationWorld.TryPlatformExit(face.Region,shape,drop,out var landing)) { Clip(landing); }
                    }
                }
                foreach (var c in local)
                {
                    if (!NavigationWorld.ResolveExit(face,c,shape,policy.GapWidth,approachBlockedDoors,out var exit)) { continue; }
                    if (exit.IsPassageSpan)
                    {
                        if (!NavigationWorld.PassageParts(face,exit,shape,parts,out var delta)) { continue; }
                        foreach (var part in parts)
                        {
                            if (NavigationWorld.PassagePoint(face,exit,shape,part,delta,out var point))
                            { buffers.Clipped.Add(point); }
                        }
                    }
                    else { Clip(exit); }
                }
                return;
            }
            foreach (var crossing in world.Crossings(face, shape, policy.GapWidth, start, end,
                ignoreDoorAccess:approachBlockedDoors))
            { Clip(crossing); }

            void Clip(Crossing crossing)
            {
                if (!crossing.To.Allows(shape)) { return; }
                if (crossing.Drop is { } drop && budget.DeferDrop(drop)) { return; }
                if (crossing.Action || crossing.Edge.A == crossing.Edge.B)
                {
                    buffers.Clipped.Add(crossing);
                    return;
                }
                if (crossing.To.Region == face.Region && crossing.To.Mode == face.Mode &&
                    clear.Covers(crossing.Edge.A,crossing.Edge.B))
                { buffers.Clipped.Add(crossing with { Landing = crossing.Edge.Middle }); }
                else
                {
                    face.Region.ClearParts(crossing.Edge,shape,face.Mode,parts,crossing.To);
                    foreach (var part in parts)
                    { buffers.Clipped.Add(crossing with { Edge = part, Landing = part.Middle }); }
                }

                // Either end of a long grounded collider can rest on a tread.
                // Offset the center, not the baked triangles. Check the entire
                // swept footprint on both sides of each candidate as usual.
                if (overhang <= 0 || face.Mode != NavAction.Walk || crossing.To.Mode != NavAction.Walk ||
                    face.Region.StairsAt(face.Region.ToLocal(crossing.Edge.Middle)) == null) { return; }
                for (int side = -1; side <= 1; side += 2)
                {
                    var shifted = crossing.Edge.Offset(new(side * overhang,0));
                    if (crossing.Gap is Gap gap && !NavigationWorld.ClipOpening(shifted,gap,shape,out shifted)) { continue; }
                    face.Region.ClearParts(shifted,shape,face.Mode,parts,crossing.To);
                    foreach (var part in parts)
                    {
                        var at = part.Middle;
                        buffers.Clipped.Add(crossing with { Edge = new(at,at), Landing = at, Action = true });
                    }
                }
            }
        }

        ExitRange Exits(Face face)
        {
            var output = buffers.Exits;
            int offset = output.Count;
            ReadOnlySpan<Portal> lines = default;
            var region = face.Region;
            if (shape.Actor != null && region.Key.Hull != null)
            {
                if (!equipment.TryGetValue(region,out var slice))
                {
                    int startIndex = buffers.Samples.Count;
                    policy.AddEnvironmentLines(region,buffers.Samples);
                    equipment[region] = slice = (startIndex,buffers.Samples.Count - startIndex);
                }
                lines = CollectionsMarshal.AsSpan(buffers.Samples).Slice(slice.Start,slice.Count);
                // Equipment can overlap a broad walking triangle without an edge of its own.
                foreach (var line in lines)
                {
                    if (!face.Clip(region.ToLocal(line.A), region.ToLocal(line.B), out float lo, out float hi)) { continue; }
                    Sample(line,lo);
                    if (hi == lo) { continue; }
                    Sample(line,hi);
                    float rise = line.B.Y - line.A.Y;
                    if (Math.Abs(rise) <= 1) { continue; }
                    float first = (src.World.Y - line.A.Y) / rise, last = (dst.World.Y - line.A.Y) / rise;
                    if (first > lo && first < hi) { Sample(line,first); }
                    if (last > lo && last < hi && last != first) { Sample(line,last); }
                }
            }
            // Clearance certifies geometry only. A custom penalty can distinguish
            // nearby samples, so keep both landings and run their callbacks.
            var clear = region.Key.Hull != null ? region.ClearArea(face,shape) : default;
            ClearCrossings(face,clear,passageShape);
            // Two near-horizontal courses through the middle of an unobstructed
            // walking band create separate labels all along the same floor.
            bool flat = face.Mode == NavAction.Walk && lines.Length == 0 && region.Platforms == null &&
                clear.Max.Y - clear.Min.Y == 2 * Region.WalkBandHalfHeight && src.World.Y == dst.World.Y && policy.PlainInterior;
            foreach (ref readonly var crossing in CollectionsMarshal.AsSpan(buffers.Clipped))
            {
                if (shape.PetInterior && crossing.To.Region.Key.Hull?.Submarine != home) { continue; }
                // Give open portals a crossing on the direct course as well as their midpoint.
                bool plain = !crossing.Action && crossing.Gap == null && crossing.ArrivalGap == null &&
                    crossing.Via == crossing.Landing;
                if (plain && shape.Character && crossing.To.Mode == face.Mode)
                {
                    // A refresh can start on a shared edge. TryIntersect excludes
                    // endpoint hits, and the midpoint may be several decks away.
                    if (face == source.Face && face.Mode == NavAction.Walk)
                    {
                        var at = MeshMath.Closest(crossing.Edge.A,crossing.Edge.B,src.World);
                        if (Vector2.DistanceSquared(at,src.World) <= 0.0001f && Vector2.DistanceSquared(at,crossing.Via) > 1)
                        { output.Add(crossing with { Entry = at, Landing = at }); }
                    }
                    if (crossing.Edge.TryIntersect(src.World, dst.World, out var point) &&
                        Vector2.DistanceSquared(point, crossing.Via) > 1)
                    {
                        bool centered = flat && crossing.To.Region == region &&
                            Math.Abs(crossing.Edge.A.Y - crossing.Edge.B.Y) == 2 * Region.WalkBandHalfHeight &&
                            Math.Abs(point.Y - crossing.Via.Y) <= Region.WalkBandHalfHeight / 2;
                        var other = centered ? region.ClearArea(crossing.To,shape) : default;
                        if (!centered || other.Min.Y != clear.Min.Y || other.Max.Y != clear.Max.Y)
                        { output.Add(crossing with { Entry = point, Landing = point }); }
                    }
                }
                if (plain)
                {
                    foreach (var line in lines)
                    {
                        if (crossing.Edge.TryIntersect(line.A,line.B,out var entry) &&
                            Vector2.DistanceSquared(entry,crossing.Via) > 1)
                        { output.Add(crossing with { Entry = entry, Landing = entry }); }
                    }
                }
                output.Add(crossing);
            }
            // Different exits can land on the same label. Resolve the exact key
            // and distance bounds once, then use indices for every incoming path.
            int accepted = offset;
            for (int i = offset; i < output.Count; i++)
            {
                ref readonly var c = ref CollectionsMarshal.AsSpan(output)[i];
                Door? blocker = null;
                int cuts = 0;
                if (c.Gap is Gap gap)
                {
                    if (NavigationWorld.StackDoors(gap,c.Via,passageShape) is { } doors)
                    {
                        if (!policy.AllowsStack(region,c.Via,doors,passageShape,out blocker,out cuts,obstacleGoal)) { continue; }
                    }
                    // Provisional clearance never grants access to a standalone door.
                    else if (passageShape.PlanStackCuts && gap.IsHorizontal && gap.IsRoomToRoom &&
                        !NavigationWorld.Usable(gap,policy.GapWidth,shape,approachBlockedDoors))
                    { continue; }
                }
                if (accepted != i) { output[accepted] = c; }
                accepted++;
                ref int label = ref CollectionsMarshal.GetValueRefOrAddDefault(buffers.Labels,
                    (c.To,c.Landing,c.ArrivalGap ?? c.Gap),out bool known);
                if (!known) { label = best.Count; best.Add(SearchCost.Infinity); }
                buffers.Bounds.Add(new(label,policy.TravelBound(c.Via,c.Landing),
                    policy.MinimumTravelCost(c.Landing,target.Point),blocker,cuts));
            }
            if (accepted < output.Count) { output.RemoveRange(accepted,output.Count-accepted); }
            return new(offset,output.Count,clear);

            void Sample(Portal line,float t)
            {
                var point = Vector2.Lerp(line.A,line.B,t);
                output.Add(new(face,new(point,point),point));
            }
        }

        // Every detour must return through one of these exact landing states.
        // Once all have labels, a more expensive prefix cannot improve any of
        // them, even if the rest of the detour were free.
        SearchCost EntryBound()
        {
            SearchCost bound = default;
            foreach (var face in incoming!)
            {
                if (!face.Allows(shape) || !access.Allows(face)) { continue; }
                if (!crossings.TryGetValue(face,out var range)) { return SearchCost.Infinity; }
                for (int i = range.Start; i < range.End; i++)
                {
                    var c = buffers.Exits[i];
                    if (c.To.Region != dst.Region) { continue; }
                    var cost = best[buffers.Bounds[i].Label];
                    if (cost > bound) { bound = cost; }
                }
            }
            return bound;
        }

        void Explore(PriorityQueue<int,SearchCost> queue, bool preferCorridor)
        {
            while (queue.TryDequeue(out int current, out var priority))
            {
                if (priority >= bestFinish) { break; }
                var v = visits[current];
                if (v.Exit >= 0 && v.G != best[buffers.Bounds[v.Exit].Label]) { continue; }
                if (v.Face.Region != dst.Region && v.G >= entryBound) { continue; }
                if (!budget.TryVisit()) { break; }
                // A live cutter request ends at the first obstruction. Never expand
                // a hypothetical landing on its other side.
                if (obstacleGoal != null && v.BlockedDoor != null)
                {
                    finish = current;
                    bestFinish = priority;
                    break;
                }
                // Only settled labels reached without a hypothetical door breach
                // are valid temporary destinations. Keep the best across slices.
                if (request.HasValue && v.G.Doors == 0)
                {
                    float d = Vector2.DistanceSquared(v.Node.World,end);
                    if (d < distance || d == distance && v.G < visits[nearest].G)
                    { nearest = current; distance = d; }
                }
                if (canSegment && preferCorridor && v.G.Doors == 0 && CanHandOff(v))
                {
                    finish = current;
                    bestFinish = v.G;
                    dst = v.Node;
                    partial = true;
                    break;
                }
                if (v.Face == target.Face)
                {
                    var cost = landingMode == null || v.Face.Region.Blocked(v.Node.World,dst.World,shape,landingMode) ||
                        ExteriorObstacles.SegmentBlocked(v.Face.Region.Key,v.Node.World,dst.World,shape)
                        ? SearchCost.Infinity : v.G + policy.Step(v.Node, dst);
                    if (float.IsFinite(cost.Travel) && cost < bestFinish) { finish = current; bestFinish = cost; }
                    // The root and goal share a face. After the normal vetoes
                    // and cost callback, an optimal straight leg needs no exits.
                    // Keep normal reconstruction and its rounded-node checks.
                    if (current == 0 && finish == 0 && src.Region.Key.Hull != null &&
                        bestFinish.Travel <= policy.TravelBound(src.World,dst.World)) { break; }
                    if (guided && preferCorridor && finish >= 0)
                    {
                        // There may be a safer final approach within the target face.
                        alternatives.Enqueue(current,v.G + buffers.Bounds[v.Exit].Remaining);
                        break;
                    }
                    if (v.G >= bestFinish) { continue; }
                }
                if (!crossings.TryGetValue(v.Face, out var exits))
                {
                    if (RefinementComplete()) { break; }
                    // Spend the extra faces on finding a feasible route. Once one
                    // exists, keep relaxing known exits without growing the search.
                    if (shape.Character && crossings.Count >= SearchBudget.InitialFaceLimit &&
                        bestFinish.Doors == 0) { continue; }
                    bool yieldExterior = sliceExterior && v.Face.Region.Key.Hull == null &&
                        finish < 0 && direct == null && crossings.Count >= sliceEnd;
                    if (yieldExterior || !budget.TryExpand())
                    {
                        if (!request.HasValue || finish >= 0 || direct != null) { continue; }
                        // Retry this exact expansion, with its original queue and
                        // priority. Do not demote the rest of the guided frontier.
                        queue.Enqueue(current,priority);
                        paused = true;
                        return;
                    }
                    crossings[v.Face] = exits = Exits(v.Face);
                }
                // Only Exits grows these lists. Visits and the queues can still grow
                // during relaxation without invalidating the three spans below.
                var exitSpan = CollectionsMarshal.AsSpan(buffers.Exits);
                var boundSpan = CollectionsMarshal.AsSpan(buffers.Bounds);
                var costs = CollectionsMarshal.AsSpan(best);
                for (int index = exits.Start; index < exits.End; index++)
                {
                    ref readonly var bounds = ref boundSpan[index];
                    ref var knownCost = ref costs[bounds.Label];
                    if (knownCost <= v.G) { continue; }
                    ref readonly var c = ref exitSpan[index];
                    var crossingPoint = c.Via;
                    if (shape.PetDrop && !PetNavigation.AllowsDescent(v.Face,v.Node.World,c,shape.Actor!))
                    { continue; }
                    var lowerBound = v.G + policy.ApproachBound(v.Node,crossingPoint) + bounds.Crossing;
                    if (lowerBound + bounds.Remaining >= bestFinish || knownCost <= lowerBound) { continue; }
                    if (!c.To.Allows(shape) || !access.Allows(c.To) && c.To.Island != source.Face.Island) { continue; }
                    RoutePoint via = new(v.Face.Region, crossingPoint, c.Gap);
                    RoutePoint landing = new(c.To.Region, c.Landing, c.ArrivalGap ?? c.Gap);
                    if (aquatic && (!Wet(via) || !Wet(landing))) continue;
                    if (shape.Crouches)
                    {
                        if (c.Gap is Gap opening && (QueryPolicy.BelowWater(via.Region,via.World) ||
                            QueryPolicy.BelowWater(landing.Region,landing.World)) &&
                            !NavigationWorld.Usable(opening,policy.GapWidth,shape with { Crouches = false },approachBlockedDoors)) { continue; }
                    }
                    // A callback may have changed the waterline since Exits.
                    if ((!exits.Clear.Covers(v.Node.World,via.World) ||
                         v.Face.Mode == NavAction.Walk && via.Region.Key.Hull is { WaterVolume: > 0 }) &&
                        via.Region.Blocked(v.Node.World,via.World,shape,v.Face.Mode)) { continue; }
                    // The sweep already tested its endpoint with this footprint.
                    // Leaving water can change the footprint even in the same face.
                    if ((via.Region != landing.Region || via.World != landing.World || v.Face.Mode != c.To.Mode ||
                        via.Region.Key.Hull == null || (v.Face.Mode != NavAction.Swim &&
                        QueryPolicy.BelowWater(via.Region,v.Node.World) && !QueryPolicy.BelowWater(via.Region,via.World))) &&
                        landing.Region.Blocked(landing.World,landing.World,shape,c.To.Mode)) { continue; }
                    if (via.Region.Key.Hull == null && ExteriorObstacles.SegmentBlocked(v.Face.Region.Key,v.Node.World,via.World,shape,
                        c.Gap != null ? c.To.Region.Key.Hull?.Submarine : null)) { continue; }
                    Door? blockedDoor = bounds.StackBlocker;
                    float step = policy.Step(v.Node, via,ignoreDoorAccess:blockedDoor != null);
                    float crossing = float.IsFinite(step) && via != landing
                        ? policy.Step(via, landing, v.Node,ignoreDoorAccess:blockedDoor != null) : 0;
                    if (blockedDoor == null && approachBlockedDoors && c.Gap?.ConnectedDoor is { CanBeTraversed: false } door &&
                        (!float.IsFinite(step + crossing) || !NavigationWorld.Usable(c.Gap,policy.GapWidth,shape)))
                    {
                        if (ObstacleSteering.AlreadyTried(shape.Actor,door.Item)) { continue; }
                        blockedDoor = door;
                        step = policy.Step(v.Node,via,ignoreDoorAccess:true);
                        crossing = float.IsFinite(step) && via != landing
                            ? policy.Step(via,landing,v.Node,ignoreDoorAccess:true) : 0;
                    }
                    var score = new SearchCost(v.G.Travel + step + crossing,
                        v.G.Doors + (blockedDoor == null ? 0 : Math.Max(1,bounds.Cuts)),
                        v.G.Drops + (c.Drop.HasValue ? 1 : 0));
                    if (!float.IsFinite(score.Travel) || knownCost <= score) { continue; }
                    bool stopAtDoor = false;
                    if (obstacleGoal != null && blockedDoor != null)
                    {
                        if (obstacleGoal == blockedDoor.Item || obstacleGoal == blockedDoor.LinkedGap) { continue; }
                        // Without a room guide, avoid unrelated doors leading away from the goal.
                        bool forward = buffers.Preferred.TryGetValue(v.Face.Region,out var here) &&
                            buffers.Preferred.TryGetValue(c.To.Region,out var there) && there.Index > here.Index;
                        if (!forward && Vector2.DistanceSquared(crossingPoint,end) >=
                            Vector2.DistanceSquared(source.Point,end)) { continue; }
                        stopAtDoor = true;
                    }
                    knownCost = score;
                    int next = visits.Count;
                    visits.Add(new(c.To, landing, score, current, index, blockedDoor));
                    if (stopAtDoor)
                    {
                        // During an ordinary search, leave cuts behind all open detours.
                        // The dedicated door pass already ruled those out. Rank its
                        // endpoints by distance without exploring every side room first.
                        if (approachBlockedDoors) { queue.Enqueue(next,new(score.Travel + bounds.Remaining)); }
                        else { alternatives.Enqueue(next,score + bounds.Remaining); }
                        continue;
                    }
                    var frame = c.To.Region.Key.Frame;
                    if (indoorPursuit && v.Face.Region.Key.Hull?.Submarine == home &&
                        c.To.Region.Key.Hull == null && c.To.Region.Key.Surface == null &&
                        !buffers.SearchingOutside)
                    {
                        buffers.Outside.Enqueue(next,score + bounds.Remaining);
                        continue;
                    }
                    if (indoorPursuit && buffers.SearchingOutside && !buffers.SearchingOcean &&
                        v.Face.Region.Key.Exterior == home && frame != home)
                    {
                        buffers.Ocean.Enqueue(next,score + bounds.Remaining);
                        continue;
                    }
                    if (guided && preferCorridor)
                    {
                        if (buffers.Preferred.TryGetValue(c.To.Region,out var guide))
                        { queue.Enqueue(next,score + guide.Tail + policy.MinimumTravelCost(landing.World,guide.Exit)); }
                        else { alternatives.Enqueue(next,score + bounds.Remaining); }
                        continue;
                    }
                    bool preferred = !preferCorridor || (preferVessel
                        ? frame == home || targetFrame != home && frame != null && home!.IsConnectedTo(frame)
                        : corridor!.Contains(c.To.Region.Key));
                    var frontier = preferred ? queue : alternatives;
                    frontier.Enqueue(next, score + bounds.Remaining);
                }
                if (checkEntries && incoming!.Contains(v.Face))
                {
                    entryBound = EntryBound();
                    checkEntries = !float.IsFinite(entryBound.Travel);
                }
            }
        }
        if (!paused && !partial && direct == null && (finish < 0 || bestFinish.Doors > 0 || visits[finish].BlockedDoor != null) &&
            request is { } live && crewGoal is { } goal &&
            TryAlternateDestination(visits,dst.Region,shape,policy,goal,end,live.Visibility,
                out int alternateIndex,out var alternate,out var alternateCost))
        {
            finish = alternateIndex;
            dst = alternate;
            bestFinish = alternateCost;
        }
        if (paused)
        {
            finish = nearest;
            bestFinish = visits[finish].G;
            dst = visits[finish].Node;
            partial = true;
        }
        if (finish < 0 && budget.Exhausted) { return direct ?? NoPath(budget.Failure); }
        if (finish < 0)
        {
            if (direct == null && (indoorPursuit || shape.PetInterior) && shape.Actor?.AIController is EnemyAIController)
            {
                var rooms = budget.FailedRooms ??= [];
                if (dst.Region.Key.Hull is Hull goalRoom) { rooms.Add(goalRoom); }
                foreach (var face in crossings.Keys)
                {
                    if (face.Region.Key.Hull is Hull room) { rooms.Add(room); }
                }
            }
            return direct ?? NoPath(policy.BlockedReason ?? "No connected triangle corridor with sufficient clearance");
        }
        var trail = buffers.Trail;
        Door? terminalDoor = null;
        Gap? terminalStack = null;
        for (int i = finish; i != 0; i = visits[i].Parent)
        {
            var v = visits[i];
            if (v.BlockedDoor == null) { trail.Add(i); continue; }
            if (!request.HasValue) return NoPath("A feasibility query cannot finish at a blocked door");
            // Walking backwards, the last gate seen is the first on the route.
            trail.Clear();
            terminalDoor = v.BlockedDoor;
            terminalStack = buffers.Bounds[v.Exit].StackBlocker != null ? buffers.Exits[v.Exit].Gap : null;
            finish = v.Parent;
            dst = new(visits[finish].Face.Region,buffers.Exits[v.Exit].Via);
        }
        trail.Reverse();
        var last = visits[finish];
        float finalCost = terminalDoor == null ? bestFinish.Travel : last.G.Travel + policy.Step(last.Node,dst);
        // The vanilla public Cost accumulates F along the parent chain. Consumers use
        // its scale for path-switch hysteresis; geometric length is a separate property.
        double accumulated = 0;
        foreach (int i in trail)
        {
            var v = visits[i];
            accumulated += v.G.Travel + policy.MinimumTravelCost(v.Node.World,dst.World);
        }
        var result = new SteeringPath { Cost = finalCost + (float)accumulated };
        Dictionary<WayPoint, PlatformDrop>? platformDrops = null;
        Dictionary<WayPoint, Portal>? swimPassages = null;
        if (terminalDoor != null)
        {
            platformDrops = AddVerifiedCrossings(result, src, dst, buffers, shape, out swimPassages);
            Register(result, "Alternative");
            return result;
        }
        Add(result, source.Face.Region, source.Point);
        Vector2 anchor = source.Point;
        Region region = source.Face.Region;
        var edges = buffers.FunnelEdges;
        void Flush(Vector2 p)
        {
            MeshMath.Funnel(anchor, edges, p, buffers.Corners);
            foreach (var corner in buffers.Corners) { AddSegment(result, region, corner, shape); }
            anchor = p; edges.Clear();
        }
        foreach (int i in trail)
        {
            var v = visits[i];
            var crossing = buffers.Exits[v.Exit];
            var edge = crossing.Edge;
            var parent = visits[v.Parent];
            bool usesEquipment = policy.EnvironmentAction(parent.Node,new(region,crossing.Via,crossing.Gap)).HasValue;
            if (usesEquipment) { Flush(parent.Node.World); }
            if (!usesEquipment && v.Face != parent.Face && crossing.Gap == null && !crossing.Action &&
                v.Face.Mode == parent.Face.Mode && (v.Face.Region == region ||
                v.Face.Region.Key.IsOcean && region.Key.IsOcean))
            {
                // Face vertices are CCW. Viewed from the old face, its outgoing edge runs right to left.
                Vector2 direction = v.Face.Region.ToWorld(v.Face.Center) - parent.Face.Region.ToWorld(parent.Face.Center);
                if (shape.Vessel != null)
                {
                    // A path along the exact edge of the vessel envelope makes the
                    // native helm brake against the wall. Leave steering room on
                    // long portals while retaining a passage through narrow ones.
                    float length = Vector2.Distance(edge.A,edge.B);
                    float inset = Math.Min(0.3f, (shape.Right - shape.Left) * 0.35f / Math.Max(1,length));
                    edge = new(Vector2.Lerp(edge.A,edge.B,inset),Vector2.Lerp(edge.B,edge.A,inset));
                }
                edges.Add(MeshMath.Cross(direction, edge.A - edge.Middle) >= 0 ? edge : new(edge.B, edge.A));
                continue;
            }
            Flush(crossing.Via);
            if (crossing.Gap is Gap gap)
            {
                // Keep a single actionable door node; the next node lies on the far side.
                var old = result.Nodes[^1];
                old.ConnectedGap = gap;
                // A ladder on the far deck cannot be grabbed through the breach.
                if (gap.ConnectedWall == null || !gap.IsHorizontal)
                { old.Ladders ??= v.Face.Region.LadderAt(crossing.Landing - v.Face.Region.Offset); }
            }
            region = v.Face.Region; anchor = crossing.Landing;
            AddLanding(result, crossing, shape, ref platformDrops, ref swimPassages);
            if (crossing.ArrivalGap!=null) { result.Nodes[^1].ConnectedGap=crossing.ArrivalGap; }
        }
        if (policy.EnvironmentAction(last.Node,dst).HasValue) { Flush(last.Node.World); }
        Flush(dst.World);
        if (policy.HasCallbacks || NavigationWorld.Instance.Frozen)
        {
            var previous = src;
            float simplifiedCost = 0;
            foreach (var wp in result.Nodes)
            {
                var key = PathViews.RegionOf(wp);
                var point = new RoutePoint(NavigationWorld.Instance.Geometry(key, shape), wp.WorldPosition, wp.ConnectedGap);
                simplifiedCost += policy.Step(previous, point);
                if ((previous.Region == point.Region || previous.Region.Key.IsOcean && point.Region.Key.IsOcean) &&
                    previous.Region.Blocked(previous.World,point.World,shape))
                {
                    simplifiedCost = float.PositiveInfinity;
                    break;
                }
                if (previous.Region.Key.Hull == null && point.Region.Key.Hull == null &&
                    ExteriorObstacles.SegmentBlocked(previous.Region.Key.IsShell ? previous.Region.Key :
                        point.Region.Key,previous.World,point.World,shape))
                {
                    simplifiedCost = float.PositiveInfinity;
                    break;
                }
                if (!float.IsFinite(simplifiedCost)) { break; }
                previous = point;
            }
            if (!float.IsFinite(simplifiedCost) || policy.EstimatesTravelTime && simplifiedCost > finalCost + 0.05f)
            {
                // Smoothing must keep the feasible, faster movement found by the search.
                result = new SteeringPath { Cost = result.Cost };
                platformDrops = AddVerifiedCrossings(result, src, dst, buffers, shape, out swimPassages);
            }
        }
        if (shape.Vessel != null && policy.DistanceOnly) { result = ShortenHelmRoute(result,shape); }
        Register(result,policy.EstimatesTravelTime ? "Mixed" : "Alternative");
        return result;

        void Register(SteeringPath path, string strategy)
        {
            if (paused) { strategy = "Pending"; }
            else if (partial) { strategy = "Segment"; }
            // Only the scratch sets are pooled. Each returned path retains
            // its own region sequence and door snapshot for live validation.
            foreach (int i in trail) { buffers.RouteRegions.Add(visits[i].Face.Region); }
            buffers.RouteRegions.Add(src.Region);
            foreach (var node in path.Nodes)
            {
                if (node.ConnectedGap is Gap gap) { buffers.RouteGaps.Add(gap); }
            }
            var record = new RouteRecord(shape, buffers.RouteRegions.ToArray(), buffers.RouteGaps.ToArray(),
                terminalDoor == null ? $"[{strategy}] {reason}" : $"[{strategy}] Approach door {terminalDoor.Item.ID} ({reason})",
                terminalDoor, platformDrops, swimPassages) { HasContinuation = partial, TravelCost = finalCost, BlockedStack = terminalStack };
            Routes.Add(path,record);
            if (paused)
            {
                buffers.Suspended = true;
                buffers.Snapshot(target.Face.Region);
                suspended.Add(path,new(request!.Value,source,target,start,buffers,nearest,approachBlockedDoors,
                    budget,corridor,resume?.SawHazard == true || policy.SawHazard)
                    { RetryStandingDoors = resume?.RetryStandingDoors == true });
            }
        }
    }
}
