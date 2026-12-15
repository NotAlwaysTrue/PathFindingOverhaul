using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class NavigationWorld
{
    // Keep the door's action plane separate from the edge of its hull.
    // Coordinates are local to the region and independent of the actor.
    internal readonly record struct PassageBand(Face Face, Portal Span, Vector2 Inset);

    private static PassageBand[] PassageBands(Region room, Gap gap)
    {
        if (room.Openings.TryGetValue(gap,out var bands)) { return bands; }
        if (room.Key.Hull is not Hull hull) { return []; }
        var bounds = hull.Rect;
        var rect = gap.Rect;
        // WorldRect is integer-rounded while a moving submarine has a fractional offset.
        var center = gap.WorldPosition - (hull.Submarine?.Position ?? Vector2.Zero);
        var origin = room.ToLocal(gap.WorldPosition);
        var inset = gap.IsHorizontal
            ? new Vector2(Math.Clamp(center.X,bounds.Left,bounds.Right) - center.X,0)
            : new Vector2(0,Math.Clamp(center.Y,bounds.Y-bounds.Height,bounds.Y) - center.Y);
        var half = gap.IsHorizontal ? new Vector2(0,rect.Height*0.5f) : new Vector2(rect.Width*0.5f,0);
        var a = origin-half;
        var b = origin+half;
        var result = new List<PassageBand>();
        foreach (var face in room.RawFaces)
        {
            if (face.Clip(a+inset,b+inset,out float lo,out float hi) && hi > lo)
            { result.Add(new(face,new(Vector2.Lerp(a,b,lo),Vector2.Lerp(a,b,hi)),inset)); }
        }
        return room.Openings[gap] = result.ToArray();
    }

    // Keep all overlaps, including those supported only by crouching triangles.
    private static IEnumerable<Crossing> PassageOverlaps(Face from, Gap gap, Region other, Gap? arrival = null)
    {
        // For docking, compare apertures along the shared tangent in world space.
        Vector2 offset = Vector2.Zero;
        if (arrival != null)
        {
            if (arrival.IsHorizontal != gap.IsHorizontal) { yield break; }
            offset = arrival.WorldPosition-gap.WorldPosition;
            if (gap.IsHorizontal) { offset.Y = 0; } else { offset.X = 0; }
        }
        foreach (var source in PassageBands(from.Region,gap))
        {
            if (source.Face != from) { continue; }
            var span = source.Span.Offset(from.Region.Offset);
            foreach (var dest in PassageBands(other,arrival ?? gap))
            {
                var peer = dest.Span.Offset(other.Offset-offset);
                var lo = Vector2.Max(span.A,peer.A);
                var hi = Vector2.Min(span.B,peer.B);
                if (gap.IsHorizontal ? hi.Y-lo.Y < 1 : hi.X-lo.X < 1) { continue; }
                Portal shared = new(lo,hi);
                yield return new(dest.Face,shared,shared.Middle+(arrival == null ? dest.Inset : offset),gap,Action:true,ArrivalGap:arrival);
            }
        }
    }

    private static IEnumerable<Crossing> PassagePoints(Face from, Crossing exit, AgentShape shape)
    {
        var parts = new List<Portal>();
        if (!PassageParts(from,exit,shape,parts,out var delta)) { yield break; }
        foreach (var part in parts)
        {
            if (PassagePoint(from,exit,shape,part,delta,out var point)) { yield return point; }
        }
    }

    internal static bool PassageParts(Face from, Crossing exit, AgentShape shape, List<Portal> parts, out Vector2 delta)
    {
        delta = exit.Landing - exit.Edge.Middle;
        if (!exit.To.Allows(shape) || !ClipOpening(exit.Edge,exit.Gap!,shape,out var span)) { return false; }
        if (exit.ArrivalGap is Gap peer)
        {
            if (!ClipOpening(span.Offset(delta),peer,shape,out var remote)) { return false; }
            span = remote.Offset(-delta);
        }
        from.Region.ClearParts(span,shape,from.Mode,parts,exit.To,delta);
        return parts.Count != 0;
    }

    internal static bool PassagePoint(Face from, Crossing exit, AgentShape shape, Portal part, Vector2 delta, out Crossing point)
    {
        var at = CrossingPoint(part,exit.Gap!,shape);
        var landing = at + delta;
        point = exit with { Edge = new(at,at), Landing = landing };
        return exit.ArrivalGap != null || !from.Region.Blocked(at,landing,shape,from.Mode) &&
            !exit.To.Region.Blocked(at,landing,shape,exit.To.Mode);
    }

    private static Vector2 CrossingPoint(Portal span, Gap gap, AgentShape shape)
    {
        if (!shape.UsesGroundedOpening(gap)) { return span.Middle; }
        // Approach at the collider's resting height where possible.
        // Stay inside the clear interval even after waypoint rounding.
        if (span.B.Y-span.A.Y <= 2) { return span.Middle; }
        float y = gap.WorldPosition.Y - gap.Rect.Height*0.5f + shape.WalkOffset;
        return new(span.Middle.X,Math.Clamp(y,span.A.Y+1,span.B.Y-1));
    }

    private static bool FitsOpening(Gap gap, Vector2 at, AgentShape shape)
    {
        var (min,max) = OpeningLimits(gap,shape);
        float value = gap.IsHorizontal ? at.Y : at.X;
        return value >= min && value <= max;
    }

    private static (float Min,float Max) OpeningLimits(Gap gap,AgentShape shape)
    {
        var center = gap.WorldPosition;
        var size = gap.Rect;
        if (shape.UsesGroundedOpening(gap))
        {
            float half = !shape.Crouches && shape.GroundedHalfSize != default ? shape.GroundedHalfSize.Y : shape.High.Y;
            // A door sill is a support. A broad gap through a stairwell is not.
            float low = gap.ConnectedDoor == null ? half : Math.Max(half,shape.WalkOffset - 1);
            return (center.Y-size.Height*0.5f+low,center.Y+size.Height*0.5f-half);
        }
        return gap.IsHorizontal
            ? (center.Y-size.Height*0.5f-shape.Low.Y,center.Y+size.Height*0.5f-shape.High.Y)
            : (center.X-size.Width*0.5f-shape.Low.X,center.X+size.Width*0.5f-shape.High.X);
    }

    // External doors and temporary docking passages have only one baked side.
    private IEnumerable<PassageAnchor> SideAnchors(Region room, Gap gap, AgentShape shape, Face? required = null)
    {
        if (GetPassageAnchors(room).TryGetValue(gap,out var primary) &&
            (required == null || primary.Face == required) && primary.Face.Allows(shape))
        {
            var at = room.ToWorld(primary.Portal);
            if (FitsOpening(gap,at,shape) && !room.Blocked(at,room.ToWorld(primary.Point),shape,primary.Face.Mode))
            { yield return primary; }
        }
        if (!room.Openings.TryGetValue(gap,out var bands)) { yield break; }
        List<Portal>? parts = null;
        foreach (var band in bands)
        {
            if (required != null && band.Face != required || !band.Face.Allows(shape) ||
                !ClipOpening(band.Span.Offset(room.Offset),gap,shape,out var edge)) { continue; }
            parts ??= [];
            room.ClearParts(edge,shape,band.Face.Mode,parts,band.Face,band.Inset);
            foreach (var part in parts)
            {
                var at = CrossingPoint(part,gap,shape);
                if (room.Blocked(at,at+band.Inset,shape,band.Face.Mode)) { continue; }
                yield return new(band.Face,room.ToLocal(at+band.Inset),room.ToLocal(at));
            }
        }
    }
}
