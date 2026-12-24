using Barotrauma;
using Barotrauma.Items.Components;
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
        if (!gap.IsHorizontal || !shape.Walk) { return span.Middle; }
        var opening = PlannedOpening(gap,shape);
        float center = opening.CenterY(gap);
        if (!shape.UsesGroundedOpening(gap,center)) { return span.Middle; }
        // Approach at the collider's resting height where possible.
        // Stay inside the clear interval even after waypoint rounding.
        if (span.B.Y-span.A.Y <= 2) { return span.Middle; }
        float y = center - opening.Height*0.5f + shape.WalkOffset;
        return new(span.Middle.X,Math.Clamp(y,span.A.Y+1,span.B.Y-1));
    }

    internal static bool FitsOpening(Gap gap, Vector2 at, AgentShape shape)
    {
        var (min,max) = OpeningLimits(gap,shape);
        float value = gap.IsHorizontal ? at.Y : at.X;
        return value >= min && value <= max;
    }

    // Keep each original gap as the crossing and interaction target. Only
    // clearance uses the connected vertical interval, in submarine coordinates.
    internal readonly record struct OpeningSpan(int Bottom, int Top, bool Sill)
    {
        internal int Height => Top-Bottom;
        internal float CenterY(Gap gap) => gap.WorldPosition.Y + (Top-gap.Rect.Y) + (gap.Rect.Height-Height)*0.5f;
    }

    internal static bool CanCutSection(Door door, Character actor) =>
        door.IsFullyClosed && !door.Impassable && WallApproach.CanBreak(door.Item) &&
        door.Item.IsInteractable(actor) && !ObstacleSteering.AlreadyTried(actor,door.Item);

    private static bool OpenSection(Gap gap, Character? actor, bool query, bool cuts) =>
        !gap.Removed && !gap.IsDisabled && !HiddenPassage(gap) && gap.ConnectedWall == null &&
        (gap.ConnectedDoor is { } door ? !door.Impassable && (door.IsFullyOpen || door.IsBroken ||
            !door.IsStuck && !door.IsJammed && door.OpeningSpeed > 0 &&
            (query || actor != null && (door.IsOpen || Instance.DoorAllowed(door,actor))) ||
            query && door.IsFullyClosed && WallApproach.CanCut(door.Item) ||
            cuts && actor != null && CanCutSection(door,actor)) : OpenBreach(gap));

    internal static OpeningSpan LiveOpening(Gap gap) => CombinedOpening(gap,null,out _);

    internal static OpeningSpan PlannedOpening(Gap gap, AgentShape shape) =>
        CombinedOpening(gap,NavigationSettings.Crew && shape.Actor?.AIController is HumanAIController ? shape.Actor : null,
            out _,cuts:shape.PlanStackCuts);

    // A single opening can meet two vertically stacked Hulls on one side.
    // Borrow clearance only at an open T junction. The crossing itself must
    // still use the original gap and lead to its original destination.
    private static Gap? SplitSection(Gap gap, Hull side, Hull shared, int y, bool above)
    {
        int Edge(Rectangle r) => above ? r.Y : r.Y-r.Height;
        if (Edge(side.Rect) != y) { (side,shared) = (shared,side); }
        var bounds = shared.Rect;
        if (Edge(side.Rect) != y || (above ? bounds.Y <= y : bounds.Y-bounds.Height >= y)) { return null; }

        bool left = side.Rect.Right == bounds.Left;
        if (!left && side.Rect.Left != bounds.Right) { return null; }
        int x = left ? bounds.Left : bounds.Right;
        var opening = gap.Rect;
        if (x < opening.Left || x > opening.Right || !OpenRoomSeam(gap)) { return null; }
        foreach (var other in shared.ConnectedGaps)
        {
            if (other == gap || !other.IsHorizontal) { continue; }
            var r = other.Rect;
            if (r.Left > x || r.Right < x || (above ? r.Y-r.Height : r.Y) != y ||
                r.Y > bounds.Y || r.Y-r.Height < bounds.Y-bounds.Height || !OpenRoomSeam(other)) { continue; }
            var neighbor = (Hull)(other.linkedTo[0] == shared ? other.linkedTo[1] : other.linkedTo[0]);
            var next = neighbor.Rect;
            if ((left ? next.Right : next.Left) != x || (above ? next.Y-next.Height : next.Y) != y ||
                r.Y > next.Y || r.Y-r.Height < next.Y-next.Height) { continue; }
            foreach (var joint in side.ConnectedGaps)
            {
                if (joint.IsHorizontal || !joint.linkedTo.Contains(neighbor) || !OpenRoomSeam(joint)) { continue; }
                var j = joint.Rect;
                // The perpendicular gap can stop at the inside edge of the
                // opening's frame. A connection elsewhere in the room won't do.
                if (j.Y-j.Height <= y && j.Y >= y &&
                    (left ? j.Left < x && j.Right >= Math.Max(opening.Left,r.Left)
                          : j.Right > x && j.Left <= Math.Min(opening.Right,r.Right))) { return other; }
            }
        }
        return null;
    }

    private static OpeningSpan CombinedOpening(Gap gap, Character? actor, out List<Gap>? doors,
        bool collect = false, Gap? exclude = null, bool query = false, bool cuts = false, List<QSection>? snapshotSections = null)
    {
        doors = null;
        var rect = gap.Rect;
        var single = new OpeningSpan(rect.Y-rect.Height,rect.Y,gap.ConnectedDoor != null);
        if (!gap.IsHorizontal || gap.IsDiagonal || !gap.IsRoomToRoom ||
            gap.linkedTo[0] is not Hull a || gap.linkedTo[1] is not Hull b ||
            a == b || a.Submarine != b.Submarine) { return single; }

        // The centers of scaled gaps can be offset. Use the same crossing
        // plane for all sections that cover the boundary between the hulls.
        var left = a.Rect;
        var right = b.Rect;
        if (left.Center.X > right.Center.X) { (left,right) = (right,left); }
        float plane = Math.Clamp((left.Right+right.Left)*0.5f,rect.Left,rect.Right);
        int floor = int.MinValue, ceiling = int.MaxValue;
        var gaps = a.ConnectedGaps;
        int capacity = gaps.Count + 2;
        Span<OpeningSpan> sections = capacity <= 34 ? stackalloc OpeningSpan[capacity] : new OpeningSpan[capacity];
        int count = 0;
        if (gap.ConnectedDoor == null && gap.ConnectedWall == null)
        {
            for (int i = 0; i < 2; i++)
            {
                var extra = SplitSection(gap,a,b,i == 0 ? single.Bottom : single.Top,above:i != 0);
                if (extra == null) { continue; }
                int topY = extra.Rect.Y, bottomY = topY-extra.Rect.Height;
                sections[count++] = new(bottomY,topY,false);
                float center = rect.Y-rect.Height*.5f;
                snapshotSections?.Add(new(extra.ID,bottomY-center,topY-center));
            }
        }
        foreach (var other in gaps)
        {
            if (other == gap || !other.IsHorizontal || other.IsDiagonal || !other.IsRoomToRoom ||
                !other.linkedTo.Contains(b)) { continue; }
            var r = other.Rect;
            if (r.Left > plane || r.Right < plane) { continue; }
            int low = r.Y-r.Height, high = r.Y;
            if (other != exclude && OpenSection(other,actor,query,cuts))
            {
                sections[count++] = new(low,high,other.ConnectedDoor != null);
                float center = rect.Y-rect.Height*.5f;
                snapshotSections?.Add(new(other.ID,low-center,high-center));
                if (collect && other.ConnectedDoor != null) { (doors ??= []).Add(other); }
            }
            else if (high <= single.Bottom) { floor = Math.Max(floor,high); }
            else if (low >= single.Top) { ceiling = Math.Min(ceiling,low); }
            else { return single; }
        }
        if (count == 0 || !OpenSection(gap,actor,query,cuts)) { return single; }

        // ConnectedGaps is unordered. Grow in both directions until the
        // connected interval stops changing. Only scaled door joints get a
        // sub-cell tolerance, and never through a closed section.
        int bottom = single.Bottom, top = single.Top;
        int doorBottom = single.Sill ? bottom : int.MaxValue;
        int doorTop = single.Sill ? top : int.MinValue;
        float margin = Submarine.GridSize.Y;
        int remaining;
        do
        {
            remaining = count;
            for (int i = count-1; i >= 0; i--)
            {
                var section = sections[i];
                if (section.Top <= floor || section.Bottom >= ceiling) { continue; }
                if (section.Bottom > top && section.Bottom >= (section.Sill ? top : doorTop)+margin ||
                    section.Top < bottom && section.Top <= (section.Sill ? bottom : doorBottom)-margin) { continue; }
                if (section.Sill)
                {
                    doorBottom = Math.Min(doorBottom,section.Bottom);
                    doorTop = Math.Max(doorTop,section.Top);
                }
                bottom = Math.Max(floor,Math.Min(bottom,section.Bottom));
                top = Math.Min(ceiling,Math.Max(top,section.Top));
                sections[i] = sections[--count];
            }
        } while (count > 0 && count < remaining);
        return new(bottom,top,doorTop != int.MinValue);
    }

    private static (float Min,float Max) OpeningLimits(Gap gap,AgentShape shape)
    {
        var center = gap.WorldPosition;
        var size = gap.Rect;
        if (!gap.IsHorizontal) { return (center.X-size.Width*0.5f-shape.Low.X,center.X+size.Width*0.5f-shape.High.X); }
        var opening = PlannedOpening(gap,shape);
        float y = opening.CenterY(gap);
        float bottom = y-opening.Height*0.5f, top = y+opening.Height*0.5f;
        var (low,high) = OpeningExtents(gap,shape,opening);
        // Only the footprint can extend into neighboring sections. A projected
        // point anchor outside its own gap cannot substitute for a walk band.
        return (Math.Max(bottom+low,center.Y-size.Height*0.5f),Math.Min(top-high,center.Y+size.Height*0.5f));
    }

    private static (float Low,float High) OpeningExtents(Gap gap, AgentShape shape, OpeningSpan opening)
    {
        float low = -shape.Low.Y, high = shape.High.Y;
        if (shape.UsesGroundedOpening(gap,opening.CenterY(gap)))
        {
            if (!shape.Crouches && shape.GroundedHalfSize != default) { high = shape.GroundedHalfSize.Y; }
            // A door sill is a support. A broad gap through a stairwell is not.
            low = opening.Sill ? Math.Max(high,shape.WalkOffset - 1) : high;
        }
        return (low,high);
    }

    // The crossing may be a bare gap between two door leaves. Only ask
    // for doors inside the same connected interval and the actor's sweep.
    internal static List<Gap>? StackDoors(Gap gap, Vector2 at, AgentShape shape)
    {
        if (!gap.IsHorizontal || !gap.IsRoomToRoom || !NavigationSettings.Crew ||
            shape.Actor?.AIController is not HumanAIController) { return null; }
        var rect = gap.Rect;
        float y = at.Y - gap.WorldPosition.Y + rect.Y - rect.Height*0.5f;
        var single = new OpeningSpan(rect.Y-rect.Height,rect.Y,gap.ConnectedDoor != null);
        var (low,high) = OpeningExtents(gap,shape,single);
        if (y-low >= single.Bottom && y+high <= single.Top) { return null; }
        var span = CombinedOpening(gap,shape.Actor,out var doors,collect:true,cuts:shape.PlanStackCuts);
        if (doors == null || span == single) { return null; }
        (low,high) = OpeningExtents(gap,shape,span);
        for (int i = doors.Count-1; i >= 0; --i)
        {
            var r = doors[i].Rect;
            float distance = Math.Max(y-low-r.Y,r.Y-r.Height-(y+high));
            // A scaled joint only supplies clearance while both adjoining
            // sections are clear, even if the collider ends inside the joint.
            if (r.Y <= span.Bottom || r.Y-r.Height >= span.Top || distance >= Submarine.GridSize.Y ||
                distance >= 0 && StackFits(gap,at,shape,CombinedOpening(gap,shape.Actor,out _,exclude:doors[i],cuts:shape.PlanStackCuts)))
            { doors.RemoveAt(i); }
        }
        if (doors.Count == 0) { return null; }
        if (gap.ConnectedDoor != null) { doors.Add(gap); }
        return doors.Exists(static g => g.ConnectedDoor is { IsFullyOpen: false, IsBroken: false }) ? doors : null;
    }

    internal static bool StackFits(Gap gap, Vector2 at, AgentShape shape, OpeningSpan span)
    {
        var (low,high) = OpeningExtents(gap,shape,span);
        float y = at.Y-span.CenterY(gap);
        // PathViews.Location rounds both coordinates to the nearest pixel.
        return y-low >= -span.Height*0.5f-0.5f && y+high <= span.Height*0.5f+0.5f;
    }

    // A common toggle cannot synchronize opposite states. Inspect only
    // direct wiring. In particular, a shared set_state signal is safe.
    internal static bool ConflictingToggle(Gap closed, List<Gap> doors)
    {
        var door = closed.ConnectedDoor;
        if (door.HasIntegratedButtons || door.Item.Connections == null ||
            !doors.Exists(static g => g.ConnectedDoor is { IsOpen: true, IsBroken: false })) { return false; }
        foreach (var input in door.Item.Connections)
        {
            if (input.Name != "toggle") { continue; }
            foreach (var output in input.Recipients)
            {
                if (!output.IsOutput || output.Item.GetComponent<Controller>() == null) { continue; }
                foreach (var target in output.Recipients)
                {
                    if (target.Name == "toggle" && target.Item.GetComponent<Door>() is { IsOpen: true, IsBroken: false } other &&
                        doors.Contains(other.LinkedGap)) { return true; }
                }
            }
        }
        return false;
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
