using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    // A shallow water layer can split a ladder just above a closed hatch. Native
    // steering needs the hatch as NextNode before the climber hits the lid.
    private static void TrimHatchApproach(List<WayPoint> nodes, Door hatch, in AgentShape shape,
        Dictionary<WayPoint, PlatformDrop>? drops, Dictionary<WayPoint, Portal>? swimPassages)
    {
        var gate = nodes[^1];
        if (gate.Ladders is not Ladder ladder || gate.CurrentHull is not Hull hull ||
            gate.Submarine != hatch.Item.Submarine) { return; }

        // The waypoint tracks the collider center. Include the full vertical
        // extent of a climber approaching from either deck.
        var blocked = hatch.Item.Rect;
        if (shape.Character && shape.Climb)
        {
            blocked.Y -= shape.Bottom;
            blocked.Height += shape.Top - shape.Bottom;
        }
        int first = nodes.Count - 1;
        while (first > 1)
        {
            var point = nodes[first - 1];
            var approach = nodes[first - 2];
            if (point.Ladders != ladder || approach.Ladders != ladder ||
                point.CurrentHull != hull || approach.CurrentHull != hull ||
                point.ConnectedGap != null || point.Stairs != null ||
                drops?.ContainsKey(point) == true || swimPassages?.ContainsKey(point) == true ||
                !Submarine.RectContains(blocked,point.Position,inclusive: true)) { break; }
            first--;
        }
        if (first == nodes.Count - 1) { return; }

        var before = nodes[first - 1];
        before.linkedTo.Remove(nodes[first]);
        gate.linkedTo.Remove(nodes[^2]);
        Link(before,gate);
        nodes.RemoveRange(first,nodes.Count - 1 - first);
    }

    private static void AddLanding(SteeringPath path, in Crossing crossing, in AgentShape shape,
        ref Dictionary<WayPoint, PlatformDrop>? drops, ref Dictionary<WayPoint,Portal>? swimPassages)
    {
        var room = crossing.To.Region;
        var landing = crossing.Landing;
        if (crossing.Gap?.ConnectedDoor is { IsHorizontal: true } hatch)
        {
            TrimHatchApproach(path.Nodes,hatch,shape,drops,swimPassages);
            // Native door checks infer travel direction from the next waypoint.
            // A rounded landing or the near edge of a hull inside the frame
            // can make the bot close the hatch before crossing it.
            if (shape.Character && path.Nodes[^1].Ladders != null && crossing.ArrivalGap == null &&
                !crossing.RequiresWater && crossing.Drop == null &&
                room.Key.Hull is Hull destination && destination.Submarine == hatch.Item.Submarine &&
                (Math.Abs(landing.Y - hatch.Item.WorldPosition.Y) < 1 ||
                 NavigationWorld.FillsHatch(crossing.Gap,destination)))
            {
                float center = hatch.Item.Position.Y;
                bool descending = path.Nodes[^1].CurrentHull is Hull source
                    ? source.Position.Y > destination.Position.Y : destination.Position.Y < center;
                float y = descending ? MathF.Ceiling(center) - 1 : MathF.Floor(center) + 1;
                landing.Y = hatch.Item.WorldPosition.Y + (y - center);
            }
        }
        Add(path, room, landing);
        if (crossing.RequiresWater)
        {
            (swimPassages ??= [])[path.Nodes[^1]] = new(room.ToLocal(crossing.Via),room.ToLocal(crossing.Landing));
        }
        if (crossing.Drop is { } drop) { (drops ??= [])[path.Nodes[^1]] = drop; }
    }

    private static Dictionary<WayPoint, PlatformDrop>? AddVerifiedCrossings(SteeringPath path, RoutePoint src,
        RoutePoint dst, SearchBuffers buffers, AgentShape shape, out Dictionary<WayPoint,Portal>? swimPassages)
    {
        swimPassages = null;
        Dictionary<WayPoint, PlatformDrop>? drops = null;
        Add(path, src.Region, src.World);
        foreach (int i in buffers.Trail)
        {
            var v = buffers.Visits[i];
            var crossing = buffers.Exits[v.Exit];
            AddDescent(path, buffers.Visits[v.Parent].Face.Region, crossing.Via, shape);
            if (crossing.Gap != null) { path.Nodes[^1].ConnectedGap = crossing.Gap; }
            AddLanding(path, crossing, shape, ref drops, ref swimPassages);
            if ((crossing.ArrivalGap ?? crossing.Gap) is Gap arrivalGap) { path.Nodes[^1].ConnectedGap = arrivalGap; }
        }
        AddDescent(path, dst.Region, dst.World, shape);
        return drops;
    }

    private static void AddSegment(SteeringPath result, Region region, Vector2 end, AgentShape shape)
    {
        Vector2 start = result.Nodes[^1].WorldPosition;
        if (region.Key.Hull != null)
        {
            int steps = (int)Math.Ceiling(Vector2.Distance(start, end) / WayPoint.LadderWaypointInterval);
            for (int i = 1; i < steps; i++)
            {
                var p = Vector2.Lerp(start, end, (float)i / steps);
                if (region.LadderAt(p - region.Offset) != null || region.StairsAt(p - region.Offset) != null)
                { Add(result, region, p); }
            }
        }
        AddDescent(result, region, end, shape);
    }

    private static void AddDescent(SteeringPath path, Region region, Vector2 end, AgentShape shape)
    {
        // Native steering can advance a node while still above it. Reserve half
        // the drop allowance for that lead, and never subdivide an unsupported fall.
        var previous = path.Nodes[^1];
        if (region.Key.Hull is Hull hull && previous.CurrentHull == hull && previous.ConnectedGap == null &&
            previous.Ladders == null && previous.Stairs == null && shape.Walk &&
            shape.Actor?.AnimController is HumanoidAnimController anim)
        {
            var start = previous.WorldPosition;
            float height = start.Y - end.Y;
            float step = ConvertUnits.ToDisplayUnits(anim.ImpactTolerance / 4);
            if (step >= 1 && height > step && height > Math.Abs(start.X-end.X) &&
                region.CoversWalkingSegment(start,end,actor:shape.Actor))
            {
                int count = (int)Math.Ceiling(height / step);
                for (int i = 1; i < count; i++) { Add(path,region,Vector2.Lerp(start,end,(float)i / count)); }
            }
        }
        Add(path,region,end);
    }

    private static void Link(WayPoint from, WayPoint to)
    {
        // Route views have a predecessor and a successor. Keep callback-only
        // views empty, and avoid List's default four slots for linked ones.
        if (from.linkedTo.Capacity == 0) { from.linkedTo.Capacity = 2; }
        if (to.linkedTo.Capacity == 0) { to.linkedTo.Capacity = 2; }
        from.linkedTo.Add(to);
        to.linkedTo.Add(from);
    }

    private static void Add(SteeringPath path, Region region, Vector2 p)
    {
        if (path.Nodes.Count > 0 && PathViews.RegionOf(path.Nodes[^1]) == region.Key && Vector2.DistanceSquared(path.Nodes[^1].WorldPosition,p) < 1) { return; }
        var view = PathViews.Create(region, p);
        if (path.Nodes.Count > 0) { Link(path.Nodes[^1], view); }
        path.AddNode(view);
    }
}
