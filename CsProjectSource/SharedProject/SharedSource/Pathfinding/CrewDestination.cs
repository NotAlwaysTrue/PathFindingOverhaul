using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class Region
{
    // A frozen face records all supports present at bake time. Its preferred
    // posture may no longer be available at the projected point.
    internal NavAction? DestinationMode(Face face, Vector2 point, AgentShape shape, QueryPolicy policy)
    {
        if (CanSwimAt(face,point,shape)) { return NavAction.Swim; }
        if (shape.Walk && face.Has(NavTag.Walk) && face.Supported(shape.Actor)) { return NavAction.Walk; }
        if (shape.Climb && face.Has(NavTag.Climb) && shape.Actor is { CanClimb: true } actor &&
            LadderAt(ToLocal(point)) is { } ladder && policy.CanUseLadder(ladder,actor)) { return NavAction.Climb; }
        return null;
    }

    internal bool CanSwimAt(Face face, Vector2 point, AgentShape shape)
    {
        if (!face.Has(NavTag.Swim) || !QueryPolicy.BelowWater(this,point)) { return false; }
        var hull = Key.Hull!;
        float bottom = hull.WorldSurface - shape.StandingOffset;
        // The hull bottom alone overestimates depth above a raised deck.
        return bottom >= hull.WorldRect.Y - hull.Rect.Height &&
            (point.Y <= bottom || !HitsObstacle(ToLocal(point),ToLocal(new(point.X,bottom)),default,null));
    }

    // If the water receded through a triangle, the point closest to the
    // objective can be dry even though a lower part still supports swimming.
    private bool TryWaterLanding(Face face, Vector2 goal, Vector2 nearest, AgentShape shape, out Vector2 point)
    {
        point = default;
        if (!face.Has(NavTag.Swim) || Key.Hull is not { WaterVolume: > 0 } hull ||
            nearest.Y < hull.WorldSurface) { return false; }
        var v = face.Vertices;
        float y = hull.WorldSurface - Offset.Y - 1;
        var a = new Vector2(Math.Min(v[0].X,Math.Min(v[1].X,v[2].X)),y);
        var b = new Vector2(Math.Max(v[0].X,Math.Max(v[1].X,v[2].X)),y);
        if (!face.Clip(a,b,out float lo,out float hi)) { return false; }
        point = ToWorld(MeshMath.Closest(Vector2.Lerp(a,b,lo),Vector2.Lerp(a,b,hi),ToLocal(goal)));
        return CanSwimAt(face,point,shape);
    }

    internal bool Buried(Vector2 point)
    {
        var center = ToLocal(point);
        var feet = center - Vector2.UnitY * (WalkOffset - WalkBandHalfHeight - 1);
        return HitsObstacle(center,feet,default,null);
    }
}

internal static partial class Navigator
{
    // Only apply objective distances when this query actually targets the
    // objective. Preflight queries can use the same finder for another point.
    private readonly record struct CrewDestination(ISpatialEntity Target, Vector2 Origin, float Reach, bool Square)
    {
        internal bool Interact => Target is Item or Character;

        internal static CrewDestination? For(AgentShape shape, Vector2 end)
        {
            if (shape.Actor?.AIController is not HumanAIController ai ||
                ai.ObjectiveManager.GetActiveObjective() is not AIObjectiveGoTo { Target: { } target } move ||
                target is Gap or Entity { Removed: true } ||
                Vector2.DistanceSquared(target.WorldPosition,end) > 16) { return null; }
            var origin = target.WorldPosition;
            bool square = !move.AlwaysUseEuclideanDistance && !shape.Actor.AnimController.InWater;
            if (!square && move.UseDistanceRelativeToAimSourcePos)
            { origin -= shape.Actor.AnimController.AimSourceWorldPos - shape.Actor.WorldPosition; }
            return new(target,origin,move.CloseEnough,square);
        }

        internal bool InRange(Vector2 point)
        {
            var d = point - Origin;
            return Square ? Math.Abs(d.X) <= Reach && Math.Abs(d.Y) <= Reach : d.LengthSquared() < Reach * Reach;
        }

        internal bool Allows(Face face, Vector2 point, AgentShape shape)
        {
            if (!Interact) { return true; }
            // A climb-only point may be within reach on the mesh while the
            // climber hangs on the opposite side of the ladder. Require a
            // supported landing or actual swimming depth for interaction.
            return InRange(point) && (face.Region.CanSwimAt(face,point,shape) ||
                face.Has(NavTag.Walk) && face.Supported(shape.Actor) &&
                (face.Has(NavTag.Stairs) || !face.Region.Buried(point))) &&
                Visible(Target.WorldPosition,point,face.Region);
        }
    }

    // A water snapshot is quantized. Even within a single bucket an exact
    // landing can dry out, or a ladder or interaction can become unavailable.
    private static bool ValidStoredDestination(Face face, Vector2 point, AgentShape shape,
        QueryPolicy policy, Vector2 end, bool visibility)
    {
        if (!policy.Endpoint(face,point,false)) { return false; }
        var room = face.Region;
        if (room.Key.Hull == null || !shape.Walk || shape.Actor?.AIController is not HumanAIController)
        { return true; }
        return room.DestinationMode(face,point,shape,policy) is { } mode &&
            !room.Blocked(point,point,shape,mode) && !ExteriorObstacles.SegmentBlocked(room.Key,point,point,shape) &&
            NavigationWorld.Instance.DockingAccess(shape).Allows(face) &&
            (!visibility || Visible(end,point,room)) && CrewDestination.For(shape,end)?.Allows(face,point,shape) != false;
    }

    // The primary goal may be on an inaccessible ledge. Before accepting a
    // cut or abandoning the search, try the faces reached without any cuts.
    // Their parent chains, door checks and travel costs are already available.
    private static bool TryAlternateDestination(List<Visit> visits, Region room, AgentShape shape,
        QueryPolicy policy, CrewDestination goal, Vector2 end, bool visibility,
        out int best, out RoutePoint destination, out SearchCost cost)
    {
        best = -1;
        destination = default;
        cost = SearchCost.Infinity;
        var access = NavigationWorld.Instance.DockingAccess(shape);
        var local = room.ToLocal(goal.Origin);
        for (int i = 0; i < visits.Count; i++)
        {
            var v = visits[i];
            if (v.Face.Region != room || v.G.Doors != 0 || v.G >= cost || !access.Allows(v.Face)) { continue; }
            var closest = room.ToWorld(v.Face.Closest(local));
            // A partial obstruction can leave the arrival usable even when
            // the closest point on this triangle has no clear approach.
            for (int sample = 0; sample < 2; sample++)
            {
                var p = sample == 0 ? closest : v.Node.World;
                if (sample == 1 && p == closest || !goal.InRange(p) ||
                    room.DestinationMode(v.Face,p,shape,policy) is not { } mode ||
                    !goal.Interact && mode == NavAction.Walk && !v.Face.Has(NavTag.Stairs) && room.Buried(p) ||
                    room.Blocked(v.Node.World,p,shape,mode) ||
                    ExteriorObstacles.SegmentBlocked(room.Key,v.Node.World,p,shape) ||
                    !policy.Endpoint(v.Face,p,false) || !goal.Allows(v.Face,p,shape) || visibility && !Visible(end,p,room))
                { continue; }
                var candidate = new RoutePoint(room,p);
                var score = v.G + policy.Step(v.Node,candidate);
                if (!float.IsFinite(score.Travel) || score >= cost) { continue; }
                best = i;
                destination = candidate;
                cost = score;
            }
        }
        return best >= 0;
    }
}
