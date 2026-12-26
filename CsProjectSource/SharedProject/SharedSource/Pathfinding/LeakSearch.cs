using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    private static SteeringPath SearchLeak(Gap leak, float reach, Vector2 a, Vector2 b, AgentShape shape,
        Hull? startHull, QueryPolicy policy, bool visibility, string description, Structure? currentStairs,
        SteeringPath? currentPath)
    {
        // A breach is centered in the wall. Its position can be outside every Hull.
        // Approach it from a linked room without requiring a passage through the breach.
        SteeringPath? repairPath = null, doorApproach = null;
        float bestScore = float.PositiveInfinity;
        bool needsTrigger = false;
        var actor = shape.Actor!;
        var aimOffset = actor.AnimController.AimSourceWorldPos - actor.WorldPosition;
        Vector2 workPosition = b - aimOffset;
        // AIObjectiveFixLeak accepts directly linked subdivisions of the same room.
        // A narrow strip beneath a window can exhaust the search budget
        // before we try the adjoining deck. Check the larger subdivision
        // first if the tool can span the strip. Linked rooms still require
        // a verified welding position, never a generic endpoint projection.
        var sides = leak.linkedTo.OfType<Hull>();
        var linked = sides.SelectMany(h => h.linkedTo.OfType<Hull>());
        bool narrow = leak.linkedTo is [Hull side] && side != actor.CurrentHull && side.Rect.Width < reach;
        var rooms = narrow ? linked.Where(h => h.Rect.Width >= reach).Union(sides).Union(linked)
            : sides.OrderByDescending(h => h == actor.CurrentHull).Union(linked);
        foreach (Hull room in rooms)
        {
            if (policy.Budget.Exhausted || narrow && repairPath != null) { break; }
            bool adjacent = leak.linkedTo.Contains(room);
            if (!adjacent && repairPath != null) { break; }
            if (room.Submarine != leak.Submarine || room.Removed) { continue; }
            var station = WeldingPosition.Select(leak, room, shape, aimOffset, reach, policy, visibility);
            if (!adjacent && station == null) { continue; }
            if (!needsTrigger && station is { } spot &&
                policy.MinimumTravelCost(a, spot.Point) + spot.Penalty >= bestScore) { continue; }
            SteeringPath SearchRoom(Vector2 target, float radius, WeldingPosition? welding = null) =>
                Search(a,target,shape,startHull,policy,visibility,description,currentStairs,currentPath,
                    false,out _,room,radius,welding:welding);

            var candidate = SearchRoom(station?.Point ?? workPosition,reach,station);
            if (adjacent && station != null && candidate.Unreachable)
            {
                station = null;
                candidate = SearchRoom(workPosition,reach);
            }
            if (adjacent && candidate.Unreachable && room.WaterVolume > 0)
            {
                // A swimmer can turn. Try the full tool radius, then inset toward the room
                // so a projection beyond a corner still stays within reach.
                candidate = SearchRoom(b,reach);
                if (candidate.Unreachable)
                {
                    var inward = room.WorldPosition - b;
                    float inset = Math.Min(inward.Length(),reach * 0.6f);
                    if (inset > 0)
                    { candidate = SearchRoom(b + Vector2.Normalize(inward) * inset,reach - inset); }
                }
                if (candidate.Unreachable && NavigationWorld.Instance.Frozen)
                {
                    // A dry anchor below a ceiling leak still needs a valid final swim.
                    var anchor = SearchRoom(b,float.PositiveInfinity);
                    if (TryFinishSwim(anchor,room,b,reach,Vector2.Distance(b,workPosition),policy,visibility))
                    { candidate = anchor; }
                    else if (!policy.Budget.Exhausted && WeldingPosition.DeckBelow(leak,room,shape,policy) is { } deck)
                    {
                        anchor = SearchRoom(deck.Point,float.PositiveInfinity,deck);
                        if (TryFinishSwim(anchor,room,b,reach,aimOffset.Length(),policy,visibility))
                        { candidate = anchor; }
                    }
                }
            }
            if (candidate.Unreachable) { continue; }
            if (Routes.TryGetValue(candidate,out var route) && route.BlockedDoor != null)
            {
                if (doorApproach == null || candidate.Cost < doorApproach.Cost) { doorApproach = candidate; }
                continue;
            }
            float score = candidate.Cost + (station?.Penalty ?? 2f);
            bool trigger = leak.linkedTo.Count > 1 && WeldingPosition.NeedsHatchTrigger(candidate, a);
            if (repairPath != null && (trigger == needsTrigger ? score >= bestScore : trigger)) { continue; }
            needsTrigger = trigger;
            bestScore = score;
            repairPath = candidate;
        }
        return repairPath ?? doorApproach ?? NoPath("No reachable welding position in a room adjoining the leak");
    }

    private static bool TryFinishSwim(SteeringPath path, Hull room, Vector2 leak, float reach,
        float aimOffset, QueryPolicy policy, bool visibility)
    {
        if (path.Unreachable || path.HasOutdoorsNodes || !Routes.TryGetValue(path,out var route) ||
            route.BlockedDoor != null || path.Nodes.LastOrDefault() is not { } last || last.CurrentHull != room)
        { return false; }

        // Leave enough range to turn in the water. Check the rounded waypoint
        // actually followed by steering, including the final underwater sweep.
        var region = NavigationWorld.Instance.Geometry(RegionKey.Room(room),route.Shape);
        var start = last.WorldPosition;
        float distance = Vector2.Distance(start,leak);
        float radius = reach - aimOffset;
        if (radius <= 1 || distance <= radius) { return false; }
        var target = Vector2.Lerp(leak,start,(radius - 1) / distance);
        var waypoint = PathViews.Create(region,target);
        var end = waypoint.WorldPosition;
        var span = new Portal(region.ToLocal(start),region.ToLocal(end));
        if (!Submarine.RectContains(room.WorldRect,end) || Vector2.Distance(leak,end) >= radius ||
            !NavigationWorld.CanSwimAcross(region,span,route.Shape) ||
            visibility && !Visible(leak,end,region) || !policy.Endpoint(region,end,false)) { return false; }
        float cost = policy.Step(new(region,start),new(region,end));
        if (!float.IsFinite(cost)) { return false; }
        Link(last,waypoint);
        path.AddNode(waypoint);
        path.Cost += cost;
        route.RequireWater(waypoint,span);
        return true;
    }
}
