using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// Penalties are in travel-time units. Keep the actual path cost intact for
// steering and environment reviews, which compare paths to the same goal.
internal readonly record struct WeldingPosition(Face Face, Vector2 Point, float Penalty)
{
    // The ladder nearest a ceiling breach can be out of tool range. Look
    // for clear footing below the breach, away from the ladder trigger.
    internal static IEnumerable<Vector2> Alternatives(Vector2 current, Vector2 previous)
    {
        foreach (var center in new[]{current,previous})
        foreach (float dx in new[]{-51f,51f,-55f,55f})
            yield return center + new Vector2(dx,0);
    }

    internal static WeldingPosition? DeckBelow(Gap leak, Hull room, AgentShape shape, QueryPolicy? policy = null)
    {
        var world = NavigationWorld.Instance;
        var region = world.Geometry(RegionKey.Room(room), shape);
        var access = world.DockingAccess(shape);
        var (face, point) = region.ProjectFor(shape, leak.WorldPosition, room.Rect.Height, (f,p) =>
            f.Mode == NavAction.Walk && p.Y < leak.WorldPosition.Y &&
            Submarine.RectContains(room.WorldRect,p) && region.LadderAt(region.ToLocal(p)) == null &&
            access.Allows(f) && world.Reachable(f,shape) &&
            !ExteriorObstacles.SegmentBlocked(region.Key,p,p,shape) &&
            (policy == null || policy.Endpoint(f,p,false)));
        return face == null ? null : new(face,point,0);
    }

    // A closed ladder hatch driven shut by a sensor may only detect a
    // character *after* crossing it. Keep the route as a fallback: a limb
    // or another crew member can still trigger the sensor.
    internal static bool NeedsHatchTrigger(SteeringPath path, Vector2 start)
    {
        var from = start;
        foreach (var node in path.Nodes)
        {
            if (node.Ladders != null && node.ConnectedDoor is { IsHorizontal: true, CanBeTraversed: false } hatch &&
                hatch.Item.GetDirectlyConnectedComponent<MotionSensor>(static c => c.Name == "set_state") is
                    { FalseOutput: "0" } sensor)
            {
                var center = sensor.Item.WorldPosition + sensor.TransformedDetectOffset;
                var rect = hatch.Item.WorldRect;
                if (from.Y > hatch.Item.WorldPosition.Y
                    ? center.Y + sensor.RangeY <= rect.Y
                    : center.Y - sensor.RangeY >= rect.Y - rect.Height) { return true; }
            }
            from = node.WorldPosition;
        }
        return false;
    }

    internal static WeldingPosition? Select(Gap leak, Hull room, AgentShape shape, Vector2 aimOffset, float reach,
        QueryPolicy? policy = null, bool visibility = false, Vector2? working = null, Vector2? failed = null)
    {
        if (reach <= 1 || shape.Actor == null || room.Submarine == null || room.Submarine != leak.Submarine) { return null; }
        var world = NavigationWorld.Instance;
        var region = world.Geometry(RegionKey.Room(room), shape);
        var access = world.DockingAccess(shape);
        var offset = room.Submarine.Position;
        var origin = leak.WorldPosition - aimOffset;
        var normal = leak.IsHorizontal ? Vector2.UnitX : Vector2.UnitY;
        normal *= Math.Sign(Vector2.Dot(room.WorldPosition - leak.WorldPosition, normal));
        // A perpendicular approach near mid-range leaves space for the
        // nozzle, and tolerates movement of the shoulder at a step.
        var ideal = origin + normal * (reach * 0.55f);
        float scale = reach * reach;
        float best = float.PositiveInfinity;
        var (face, point) = region.ProjectFor(shape, ideal, reach + Vector2.Distance(ideal, origin),
            Allowed, placementPenalty: Penalty);
        if (face == null)
        {
            // At a corner, the closest projection to the ideal can fall
            // outside tool range even when part of the same face is usable.
            (face, point) = region.ProjectFor(shape, origin, reach, Allowed);
            // A projection onto the shared edge of two hulls fails the strict
            // room containment test. Try just inside, still measuring tool
            // range and visibility from the original aim position.
            const int inset = 4;
            if (face == null && room.WorldRect is { } rect && rect.Width > 2 * inset && rect.Height > 2 * inset)
            {
                var inside = Vector2.Clamp(origin, new(rect.X + inset, rect.Y - rect.Height + inset),
                    new(rect.Right - inset, rect.Y - inset));
                if (inside != origin) { (face, point) = region.ProjectFor(shape, inside, reach, Allowed); }
            }
            if (face == null && policy == null)
            {
                // The nearest point of a wide floor may lie inside a previous failure radius.
                foreach (var candidate in Alternatives(shape.Actor.WorldPosition,failed + offset ?? origin))
                {
                    (face,point) = region.ProjectFor(shape,candidate,reach,Allowed);
                    if (face != null) break;
                }
            }
            if (face == null) { return null; }
            Penalty(face, point);
        }
        return new(face, point, best);

        bool Allowed(Face face, Vector2 p)
        {
            if (Vector2.DistanceSquared(p, origin) >= scale ||
                !access.Allows(face) || !Submarine.RectContains(room.WorldRect, p)) { return false; }
            // A recovery must move beyond GoTo's minimum arrival radius.
            if (policy == null && (face.Mode != NavAction.Walk ||
                Vector2.DistanceSquared(shape.Actor.WorldPosition, p) <= 50 * 50 ||
                failed is Vector2 last && Vector2.DistanceSquared(last, p - offset) <= 50 * 50)) { return false; }
            return !ExteriorObstacles.SegmentBlocked(region.Key, p, p, shape) &&
                (policy == null || policy.Endpoint(face, p, false)) &&
                (!visibility || Navigator.Visible(origin, p, region)) && world.Reachable(face, shape);
        }

        float Penalty(Face face, Vector2 p)
        {
            float penalty = Math.Max(0, Vector2.Distance(p, origin) / reach - 0.75f) * 6;
            if (face.Mode == NavAction.Climb) { penalty += 2; }
            else if (face.Has(NavTag.Stairs) || face.Has(NavTag.Climb)) { penalty += 0.5f; }
            if (working is Vector2 good) { penalty += Vector2.Distance(p - offset, good) / reach; }
            float distanceCost = Vector2.DistanceSquared(p, ideal) / scale;
            if (distanceCost + penalty >= best) { return float.PositiveInfinity; }

            // Another layer can still be welded through with some tools.
            // Prefer a clear line without discarding layered hulls entirely.
            var start = ConvertUnits.ToSimUnits(p + aimOffset - offset);
            if (Submarine.PickBody(start, leak.SimPosition, collisionCategory: Physics.CollisionWall,
                customPredicate: f => f.Body.UserData is Structure { IsPlatform: false, StairDirection: Direction.None } wall &&
                    wall != leak.ConnectedWall) != null) { penalty += 3; }
            best = Math.Min(best, distanceCost + penalty);
            return penalty * scale;
        }
    }
}
