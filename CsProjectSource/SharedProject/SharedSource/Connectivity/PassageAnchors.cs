using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed class PassageAnchor(Face face,Vector2 point,Vector2 portal)
{
    internal readonly Face Face = face;
    internal readonly Vector2 Point = point, Portal = portal;
    internal Vector2 ExteriorPosition = new(float.NaN);
    internal AgentShape ExteriorShape;
    internal Face? ExteriorFace;
    internal Vector2 ExteriorLanding;
}

internal sealed partial class NavigationWorld
{
    internal static Vector2 OutsidePoint(Gap gap, Hull h, AgentShape shape)
    {
        Vector2 d = gap.WorldPosition - h.WorldPosition;
        Vector2 axis = gap.IsHorizontal ? new(Math.Sign(d.X), 0) : new(0, Math.Sign(d.Y));
        float margin = gap.IsHorizontal ? shape.Right + gap.Rect.Width / 2 : shape.Top + gap.Rect.Height / 2;
        return gap.WorldPosition + axis * (margin + 8);
    }

    private Dictionary<Gap,PassageAnchor> GetPassageAnchors(Region room)
    {
        var passages = room.Passages;
        if (room.PassagesPrepared || room.Key.Hull is not Hull hull) { return passages; }
        var shape = MinimumCharacterShape with { StandingOffset = room.WalkOffset };
        foreach (var gap in bakedPassages.GetValueOrDefault(hull) ?? [])
        {
            if (gap.Removed) { continue; }
            PassageBands(room,gap);
            if (gap.IsRoomToRoom && gap.linkedTo.OfType<Hull>().FirstOrDefault(h => h != hull) is Hull other &&
                TraversalAnchor(gap,room,Geometry(RegionKey.Room(other),shape),shape) is { } traversal)
            {
                passages.Add(gap,traversal.Inner);
                continue;
            }
            var portal = GapEntry(gap,hull,room.WalkOffset);
            var point = room.Project(portal,48,(f,_) => f.Allows(shape));
            if (point.Face != null) { passages.Add(gap,new(point.Face,room.ToLocal(point.Point),room.ToLocal(portal))); }
        }
        room.PassagesPrepared = true;
        return passages;
    }

    private static (PassageAnchor Inner, PassageAnchor Outer)? TraversalAnchor(Gap gap, Region room, Region peer, AgentShape shape)
    {
        if (room.Key.Hull is not Hull inside || peer.Key.Hull is not Hull other || inside.Submarine != other.Submarine)
        { return null; }
        // Use the same samples when either hull requests its side of the opening.
        var first = inside.ID < other.ID ? room : peer;
        var second = first == room ? peer : room;
        var a = inside.WorldRect;
        var b = other.WorldRect;
        var opening = gap.WorldRect;
        var center = gap.WorldPosition;
        bool horizontal = gap.IsHorizontal;
        if (horizontal ? a.Center.X > b.Center.X : a.Y > b.Y) { (a,b) = (b,a); }
        // A door may sit away from the boundary between its hulls. Its action
        // node has to stay on the actual opening plane for the door steering.
        float plane = horizontal
            ? Math.Clamp((a.Right + b.Left) * 0.5f,opening.Left,opening.Right)
            : Math.Clamp((a.Y + b.Y - b.Height) * 0.5f,opening.Y - opening.Height,opening.Y);
        float landingTolerance = 12;
        if (gap.ConnectedDoor != null)
        {
            float doorPlane = horizontal ? center.X : center.Y;
            landingTolerance += Math.Abs(doorPlane-plane);
            plane = doorPlane;
        }
        float min = horizontal ? opening.Y - opening.Height - shape.Low.Y : opening.Left - shape.Low.X;
        float max = horizontal ? opening.Y - shape.High.Y : opening.Right - shape.High.X;
        float best = float.PositiveInfinity;
        Vector2 portal = default;
        (Face? Face, Vector2 Point) inner = default, outer = default;
        if (!horizontal && shape.Climb)
        {
            foreach (var ladder in first.Ladders)
            {
                if (!second.Ladders.Contains(ladder) || ladder.Item.Removed || ladder.Item.IsHidden ||
                    ladder.Item.NonInteractable) { continue; }
                var bounds = ladder.Item.WorldRect;
                float x = ladder.Item.WorldPosition.X;
                Sample(new(x,bounds.Y-bounds.Height),new(x,bounds.Y));
            }
        }
        if (shape.Walk)
        {
            foreach (var (stairs,segment) in first.StairRuns)
            {
                if (stairs.Removed || stairs.IsDisabled || !second.StairRuns.Any(run => run.Stair == stairs)) { continue; }
                Sample(first.ToWorld(segment.A),first.ToWorld(segment.B));
            }
        }
        if (inner.Face == null || outer.Face == null) { return null; }
        return (new(inner.Face,room.ToLocal(inner.Point),room.ToLocal(portal)),
                new(outer.Face,peer.ToLocal(outer.Point),peer.ToLocal(portal)));

        void Sample(Vector2 start, Vector2 end)
        {
            float low = horizontal ? start.X : start.Y;
            float high = horizontal ? end.X : end.Y;
            // The ladder or ramp must continue through the opening.
            if (plane <= Math.Min(low,high) || plane >= Math.Max(low,high)) { return; }
            var at = Vector2.Lerp(start,end,(plane-low)/(high-low));
            float across = horizontal ? at.Y : at.X;
            float distance = Vector2.DistanceSquared(at,center);
            if (across < min || across > max || distance >= best) { return; }
            // Only bridge the small gap between the traversable surface and
            // its clipped faces. A distant floor is not a ladder landing.
            var from = first.Project(at,landingTolerance,(f,_) => f.Allows(shape));
            if (from.Face == null) { return; }
            var to = second.Project(at,landingTolerance,(f,_) => f.Allows(shape));
            if (to.Face == null) { return; }
            best = distance;
            portal = at;
            (inner,outer) = room == first ? (from,to) : (to,from);
        }
    }

    private IEnumerable<Crossing> ExteriorPassages(Face from, Gap gap, Hull inside, AgentShape shape)
    {
        var room = Geometry(RegionKey.Room(inside),shape);
        var required = from.Region == room ? from : null;
        foreach (var anchor in SideAnchors(room,gap,shape,required))
        {
            if (ThroughGap(from,gap,inside,shape,anchor) is Crossing exit) { yield return exit; }
        }
    }

    private Crossing? ThroughGap(Face from, Gap gap, Hull inside, AgentShape shape, PassageAnchor? selected = null)
    {
        var hulls = gap.linkedTo.OfType<Hull>();
        Hull? other = hulls.FirstOrDefault(h => h != inside);
        if (gap.IsRoomToRoom && other == null) { return null; }
        if (frozen || preparing)
        {
            var room = Geometry(RegionKey.Room(inside),shape);
            var anchor = selected ?? GetPassageAnchors(room).GetValueOrDefault(gap);
            if (anchor == null) { return null; }
            Vector2 portal = anchor.Portal + room.Offset;
            Face? to;
            Vector2 landing;
            if (other != null)
            {
                var neighbor = Geometry(RegionKey.Room(other),shape);
                if (!GetPassageAnchors(neighbor).TryGetValue(gap,out var peer)) { return null; }
                to = peer.Face; landing = peer.Point + neighbor.Offset;
            }
            else
            {
                Vector2 outside = OutsidePoint(gap,inside,shape);
                if (gap.IsHorizontal) { outside.Y = portal.Y; } else { outside.X = portal.X; }
                if (outside != anchor.ExteriorPosition || anchor.ExteriorShape != Profile(shape))
                {
                    // Only the attachment of an existing portal to the sea moves.
                    RefreshExterior(anchor,outside,shape);
                }
                to = anchor.ExteriorFace; landing = anchor.ExteriorLanding;
            }
            if (to == null || frozen && other == null && ExteriorObstacles.SegmentBlocked(to.Region.Key,portal,landing,shape))
            { return null; }
            if (from == anchor.Face) { return new(to,new(portal,portal),landing,gap); }
            // The outside outline includes the entire hull. Stop the exterior
            // sweep at the clear approach, then use the gap to cross its outline.
            if (from == to && other == null)
            { return new(anchor.Face,new(landing,landing),anchor.Point + room.Offset,gap,Action:true,ArrivalGap:gap); }
            if (from == to) { return new(anchor.Face,new(portal,portal),anchor.Point + room.Offset,gap); }
            return null;
        }
        Vector2 at = GapEntry(gap,inside,RoomLayer(shape).StandingOffset);
        var inner = Geometry(RegionKey.Room(inside), shape);
        if (other != null)
        {
            var neighbor = Geometry(RegionKey.Room(other),shape);
            if (TraversalAnchor(gap,inner,neighbor,shape) is { } traversal)
            {
                var (anchor,peer) = traversal;
                at = inner.ToWorld(anchor.Portal);
                if (from == anchor.Face) { return new(peer.Face,new(at,at),neighbor.ToWorld(peer.Point),gap); }
                if (from == peer.Face) { return new(anchor.Face,new(at,at),inner.ToWorld(anchor.Point),gap); }
                return null;
            }
        }
        var first = inner.Project(at, Math.Max(48, shape.Top + 20), (f,_) => f.Allows(shape));
        Vector2 outPoint = other == null ? OutsidePoint(gap, inside, shape) : at;
        var outer = Geometry(other == null ? RegionKey.Ocean(outPoint) : RegionKey.Room(other), shape);
        var second = outer.Project(outPoint, Math.Max(48, shape.Top + 20), (f,_) => f.Allows(shape));
        if (first.Face == null || second.Face == null) { return null; }
        if (from == first.Face) { return new(second.Face, new(at, at), second.Point, gap); }
        if (from == second.Face) { return new(first.Face, new(at, at), first.Point, gap); }
        return null;
    }

    private void RefreshExterior(PassageAnchor anchor,Vector2 outside,AgentShape shape)
    {
        var key=OpenWaterKey(outside,shape,anchor.Face.Region.Key.Hull?.Submarine);
        var projected = Geometry(key,shape).ProjectFor(shape,outside,Math.Max(48,shape.Top+20),(_,_) => true);
        anchor.ExteriorPosition = outside;
        anchor.ExteriorShape = Profile(shape);
        anchor.ExteriorFace = projected.Face;
        anchor.ExteriorLanding = projected.Point;
    }

    internal static Vector2 GapEntry(Gap gap, Hull inside, int height)
    {
        Vector2 at = gap.WorldPosition;
        if (gap.IsHorizontal && inside.WorldSurface < at.Y)
        { at.Y = gap.WorldRect.Y - gap.Rect.Height + height; }
        return at;
    }
}
