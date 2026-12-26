using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    private static SteeringPath SearchHelmExit(Vector2 start, Vector2 end, Level level, AgentShape shape,
        QueryPolicy policy, bool visibility, string reason)
    {
        var (sourceFace, sourcePoint) = Endpoint(start, shape, null, policy, true, visibility);
        var world = NavigationWorld.Instance;
        if (sourceFace == null && world.Frozen && shape.Vessel != null && !world.SegmentFits(start,start,shape))
        {
            // The expanded seabed can cover an entire tile. Look across its
            // boundary within the normal projection radius. Only leave existing
            // overlaps; never enter another solid on the way to open water.
            var spans = new List<(float Start,float End)>();
            foreach (var (face, point) in world.ClosestOceanPoints(start, level, shape))
            {
                if (Vector2.DistanceSquared(start,point) > (shape.High - shape.Low).LengthSquared()) { break; }
                if (!policy.Endpoint(face,point,true) || !Visible(start,point,face.Region) ||
                    ExteriorObstacles.Blocked(start,point,shape)) { continue; }
                spans.Clear();
                world.OceanClearanceBlocked(start,point,shape,spans,checkBakedHull:true);
                if (spans.Count == 0 || spans.Exists(hit => hit.Start > 0 || hit.End >= 1)) { continue; }
                (sourceFace,sourcePoint) = (face,point);
                break;
            }
        }
        if (sourceFace == null) { return NoPath("No visible traversable start for this vessel"); }
        var source = (Face: sourceFace, Point: sourcePoint);
        // A grounded vessel can project just a few metres onto the clearance
        // boundary. Vanilla slows down within 500 units of that node, sometimes
        // before the boat has enough buoyancy to leave the bottom. Continue the
        // same escape direction into clear water, never across another obstacle.
        var outward = sourcePoint - start;
        if (outward.LengthSquared() > 1 && !world.SegmentFits(start,start,shape))
        {
            var aim = sourcePoint + Vector2.Normalize(outward) * 500;
            var recovery = Endpoint(aim,shape,null,policy,true,visibility);
            if (recovery.Face != null && Vector2.DistanceSquared(aim,recovery.Point) < 1 &&
                world.SegmentFits(sourcePoint,recovery.Point,shape))
            { source = (recovery.Face,recovery.Point); }
        }
        // A passage marker on the ceiling starts the visibility ray on the
        // barrier itself. The ocean mesh still keeps the entire hull below it.
        var barrier = end.Y == level.Size.Y ? level.TopBarrier : null;
        foreach (var target in world.ClosestOceanPoints(end, level, shape))
        {
            if (policy.Budget.Exhausted) { break; }
            var region = target.Face.Region;
            if (!policy.Endpoint(target.Face, target.Point, false) ||
                visibility && !Visible(end, target.Point, region, barrier)) { continue; }
            var path = SearchRoute(start, target.Point, shape, policy, reason, false, null, source, target);
            if (path.Unreachable && source.Point != sourcePoint)
            {
                source = (sourceFace,sourcePoint);
                path = SearchRoute(start, target.Point, shape, policy, reason, false, null, source, target);
            }
            if (!path.Unreachable) { return path; }
        }
        return NoPath("No reachable exit point for this vessel");
    }

    private static SteeringPath ShortenHelmRoute(SteeringPath route,AgentShape vessel)
    {
        var nodes = route.Nodes;
        if (nodes.Count < 3) { return route; }
        var result = new SteeringPath { Cost=route.Cost };
        int i = 0;
        while (true)
        {
            var at = nodes[i];
            at.linkedTo.Clear();
            if (result.Nodes.Count > 0) { Link(result.Nodes[^1], at); }
            result.AddNode(at);
            if (i == nodes.Count-1) { return result; }
            int next = i+1;
            if (PathViews.RegionOf(at).IsOcean && PathViews.RegionOf(nodes[next]).IsOcean)
            {
                while (next+1 < nodes.Count && PathViews.RegionOf(nodes[next+1]).IsOcean &&
                    NavigationWorld.Instance.SegmentFits(at.WorldPosition,nodes[next+1].WorldPosition,vessel))
                { next++; }
            }
            i = next;
        }
    }
}
