using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using FarseerPhysics.Collision.Shapes;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed class BoundaryConstraints
{
    internal readonly record struct Neighbor(Vector2 Offset, Vector2 Velocity, float Radius, float Share, ushort Id, float Score);
    internal readonly List<Neighbor> Obstacles = new(12);
    private AvoidanceAgent self;
    private Vector2 frame, desired;
    private float speed;
    private OrcaSolver solver = null!;

    internal static bool Fits(Character actor, AgentShape shape, Vector2 a, Vector2 b)
    {
        if (actor.CurrentHull is Hull hull)
        {
            if (!Submarine.RectContains(hull.WorldRect,b)) { return CrossingGap(actor,shape,a,b); }
            if (b.Y > hull.WorldSurface) { return false; }
            return !NavigationWorld.Instance.Geometry(RegionKey.Room(hull), shape).Blocked(a, b, shape, NavAction.Swim);
        }
        if (ExteriorObstacles.Blocked(a,b,shape)) { return CrossingGap(actor,shape,a,b); }
        return !NavigationWorld.Instance.OceanClearanceBlocked(a,b,shape,null);
    }

    // The half-second sweep can reach an opening before its waypoint is
    // current. Look across one approach corner or landing, never another gap.
    private static int AdjacentGapIndex(SteeringPath path, WayPoint node, int step)
    {
        int index = path.CurrentIndex + step;
        if ((uint)index < (uint)path.Nodes.Count && path.Nodes[index] is { ConnectedGap: null } corner &&
            corner.CurrentHull == node.CurrentHull) { index += step; }
        return index;
    }

    // A replan can discard the exit waypoint before the swimmer clears the
    // vessel outline. Only consider an opening still touching the collider
    // in the room immediately behind it, in the same physics frame.
    private static Gap? OverlappingExit(Submarine sub, AgentShape shape, Vector2 from, Vector2 to)
    {
        var back = (from-to).ClampLength(Math.Max(shape.Right,shape.Top));
        if (Hull.FindHull(from+back) is not Hull room || room.Submarine != sub) { return null; }
        foreach (var gap in room.ConnectedGaps)
        {
            if (gap.IsRoomToRoom || gap.Submarine != sub || gap.ConnectedWall != null) { continue; }
            var offset = from - gap.WorldPosition;
            bool overlaps = gap.IsHorizontal
                ? Math.Abs(offset.X) <= gap.Rect.Width * 0.5f + shape.Right
                : Math.Abs(offset.Y) <= gap.Rect.Height * 0.5f + shape.Top;
            if (overlaps && NavigationWorld.FitsOpening(gap,from,shape)) { return gap; }
        }
        return null;
    }

    private static bool CrossingGap(Character actor, AgentShape shape, Vector2 from, Vector2 to)
    {
        if (actor.AIController is not HumanAIController { SteeringManager: IndoorsSteeringManager
                { CurrentPath: { Unreachable: false, CurrentNode: { } node } path } } ||
            !Navigator.Routes.TryGetValue(path,out var route) || route.Shape.Actor != actor) { return false; }
        var origin = actor.CurrentHull;
        bool approaching = node.CurrentHull == origin;
        int index = path.CurrentIndex;
        bool clearingExit = false;
        // The hull changes before the swimmer's trailing edge clears the
        // vessel outline. The first ocean waypoint may already be behind us.
        if (node.ConnectedGap == null)
        {
            if (origin == null && approaching)
            {
                index = AdjacentGapIndex(path,node,-1);
                clearingExit = (uint)index < (uint)path.Nodes.Count &&
                    path.Nodes[index] is { CurrentHull: not null, ConnectedGap.IsRoomToRoom: false };
            }
            // Native swim steering can advance several landing nodes while
            // the current pushes the swimmer back through the doorway. Trace
            // only this room's landing, never past another gap or boundary.
            if (!approaching && origin != null && node.CurrentHull != null)
            {
                index--;
                while (index >= 0 && path.Nodes[index] is { ConnectedGap: null } landing &&
                    landing.CurrentHull == node.CurrentHull) { index--; }
            }
            else if (!clearingExit) { index = AdjacentGapIndex(path,node,approaching ? 1 : -1); }
        }
        Gap? opening = (uint)index < (uint)path.Nodes.Count ? path.Nodes[index].ConnectedGap : null;
        if (opening == null && origin == null && approaching && actor.Submarine is { Removed: false } sub)
        {
            opening = OverlappingExit(sub,shape,from,to);
            clearingExit = opening != null;
        }
        if (opening is not { ConnectedWall: null, Submarine: { Removed: false } vessel } gap ||
            !NavigationWorld.Usable(gap,0,shape)) { return false; }

        var door = gap.ConnectedDoor;
        bool exiting = !gap.IsRoomToRoom && (origin != null || clearingExit);
        Hull room;
        if (exiting)
        {
            if (door is { CanBeTraversed: false } || gap.linkedTo is not [Hull exit] ||
                exit.Submarine != vessel || (origin != null && exit != origin) ||
                (!clearingExit && (index + 1 >= path.Nodes.Count || path.Nodes[index + 1].CurrentHull != null))) { return false; }
            room = exit;
        }
        else if (origin == null)
        {
            if (gap.IsRoomToRoom || gap.linkedTo is not [Hull entry] ||
                (!approaching && node.CurrentHull != entry)) { return false; }
            room = entry;
        }
        else
        {
            // From a flooded airlock the next room may already be dry. Only
            // accept the actual destination across this open passage.
            if (door is { CanBeTraversed: false } || !gap.linkedTo.Contains(origin) ||
                node.CurrentHull is not Hull destination || destination == origin ||
                origin.Submarine != vessel || destination.Submarine != vessel ||
                !gap.linkedTo.Contains(destination) || !Submarine.RectContains(destination.WorldRect,to)) { return false; }
            room = destination;
        }

        var center = gap.WorldPosition;
        var delta = to - from;
        float travel = gap.IsHorizontal ? delta.X : delta.Y;
        var direction = exiting ? center - room.WorldPosition : room.WorldPosition - center;
        if (travel * (gap.IsHorizontal ? direction.X : direction.Y) <= 0) { return false; }
        float distance = gap.IsHorizontal ? center.X - from.X : center.Y - from.Y;
        float margin = gap.IsHorizontal ? gap.Rect.Width * 0.5f + shape.Right : gap.Rect.Height * 0.5f + shape.Top;
        if (Math.Abs(distance) > Math.Abs(travel) + margin) { return false; }
        if (door is { CanBeTraversed: false })
        {
            // Don't project through a closed door while seeking its control.
            // Stop the sweep at the outside waypoint and keep the collider out.
            if (!approaching) { return false; }
            delta = delta.ClampLength(Vector2.Distance(from,node.WorldPosition));
            to = from + delta;
            travel = gap.IsHorizontal ? delta.X : delta.Y;
            float clearance = gap.IsHorizontal ? shape.Right : shape.Top;
            if (travel == 0 || Math.Sign(travel) * (distance - travel) < clearance) { return false; }
        }
        float t = Math.Clamp(distance / travel,0,1);
        var at = from + delta * t;
        if (!NavigationWorld.FitsOpening(gap,at,shape)) { return false; }
        if (origin == null || exiting)
        {
            // The ocean outline covers the whole vessel. Sweep its real walls
            // and keep all other vessels and terrain in the obstacle check.
            return ExteriorObstacles.ApproachClear(vessel,from,to,shape) &&
                ExteriorObstacles.BreachClear(vessel,from,to,shape);
        }
        var world = NavigationWorld.Instance;
        return !world.Geometry(RegionKey.Room(origin),shape).Blocked(from,at,shape,NavAction.Swim) &&
            !world.Geometry(RegionKey.Room(room),shape).Blocked(at,to,shape,NavAction.Swim);
    }

    internal void Collect(AvoidanceAgent agent, Vector2 preferred, OrcaSolver output, SpatialHash hash, List<AvoidanceAgent> candidates)
    {
        Obstacles.Clear();
        self = agent; solver = output; speed = preferred.Length(); desired = preferred;
        frame = ConvertUnits.ToDisplayUnits(agent.Actor.Submarine?.Velocity ?? Vector2.Zero);
        float reach = agent.Radius + 1.2f * (speed + frame.Length());
        // Swimmers normally pass through other character colliders. Peers in
        // the same formation should still give each other room to manoeuvre.
        bool inFormation = FormationCoordinator.TryActive(agent.Actor, out var slot);
        bool checkCharacters = inFormation;
        foreach (var f in agent.Body.FixtureList)
        {
            if (f.CollisionGroup > 0 || (f.CollidesWith & hash.CharacterCategories) != 0) { checkCharacters = true; break; }
        }
        if (checkCharacters) { hash.Nearby(agent.Position, reach, candidates); }
        else { candidates.Clear(); }
        foreach (var other in candidates)
        {
            if (other.Actor == agent.Actor || other.Actor.Submarine != agent.Actor.Submarine) { continue; }
            if (inFormation && other.Active && other.Actor.CurrentHull == agent.Actor.CurrentHull &&
                FormationCoordinator.TryActive(other.Actor, out var peer) && peer.Key == slot.Key)
            {
                Add(other.Position, other.Velocity - frame, other.Radius, 0.5f, other.Actor.ID);
                continue;
            }
            foreach (var f in other.Body.FixtureList)
            {
                if (!CollisionFilter.Blocks(self, f, 0, preferred.Y)) { continue; }
                Add(other.Position, other.Velocity - frame, other.Radius, other.Active ? 0.5f : 1, other.Actor.ID);
                break;
            }
        }
        foreach (var f in hash.Fixtures(ConvertUnits.ToDisplayUnits(self.Body.Position), reach + 800)) { Visit(f); }
        OrderWalls(solver);
        self = default;
    }

    private void Add(Vector2 point, Vector2 velocity, float radius, float responsibility, ushort id)
    {
        var delta = point - self.Position;
        float eta = (delta.Length() - self.Radius - radius) / Math.Max(1, speed + velocity.Length());
        Insert(new(delta,velocity,radius,responsibility,id,eta));
    }

    internal void Insert(Neighbor item)
    {
        if (item.Score > 1.2f) return;
        int index = Obstacles.Count;
        while (index > 0 && Compare(Obstacles[index-1],item) > 0) index--;
        if (index >= 12) return;
        if (Obstacles.Count == 12) Obstacles.RemoveAt(11);
        Obstacles.Insert(index,item);

        static int Compare(Neighbor a, Neighbor b) =>
            (a.Score,a.Id,a.Offset.X,a.Offset.Y,a.Velocity.X,a.Velocity.Y,a.Radius,a.Share)
            .CompareTo((b.Score,b.Id,b.Offset.X,b.Offset.Y,b.Velocity.X,b.Velocity.Y,b.Radius,b.Share));
    }

    internal static void OrderWalls(OrcaSolver solver) => solver.Lines.Sort(static (a,b) =>
        (a.Direction.X,a.Direction.Y,a.Point.X,a.Point.Y).CompareTo((b.Direction.X,b.Direction.Y,b.Point.X,b.Point.Y)));

    private bool Visit(Fixture f)
    {
        var body = f.Body;
        if (body is not { Enabled: true } || f.IsSensor || body == self.Body || body.UserData is Character or Limb) { return true; }
        if (body.UserData is Submarine && self.Actor.Submarine != null) { return true; }
        f.GetAABB(out var box, 0);
        var separation = self.Body.Position - Vector2.Clamp(self.Body.Position, box.LowerBound, box.UpperBound);
        float limitDistance = ConvertUnits.ToSimUnits(self.Radius + speed * 1.2f) + body.LinearVelocity.Length() * 1.2f;
        if (separation.LengthSquared() > limitDistance * limitDistance) { return true; }
        if (body.UserData is Item item && item.Submarine != self.Actor.Submarine) { return true; }
        if (!CollisionFilter.Blocks(self, f, ConvertUnits.ToDisplayUnits(box.UpperBound.Y) + (self.Actor.Submarine?.Position.Y ?? 0), desired.Y)) { return true; }
        Vector2 at = self.Body.Position;
        if (!Closest(f, at, out var point, out float radius)) { return true; }
        var offset = ConvertUnits.ToDisplayUnits(point - at);
        var velocity = ConvertUnits.ToDisplayUnits(body.GetLinearVelocityFromWorldPoint(point));
        if (body.BodyType != BodyType.Static)
        {
            Add(self.Position + offset, velocity, radius, 1, (body.UserData as Entity)?.ID ?? 0);
            return true;
        }
        float dist = offset.Length();
        if (dist < 0.01f || dist > speed * 0.5f + radius + self.Radius) { return true; }
        var normal = offset / dist;
        float limit = Math.Max(0, dist - radius - self.Radius) / 0.5f;
        // Later neighbours can push a safe preferred velocity into this boundary.
        solver.Lines.Add(new() { Point = normal * limit, Direction = new(-normal.Y, normal.X) });
        return true;
    }

    internal static bool Closest(Fixture f, Vector2 at, out Vector2 point, out float radius)
    {
        radius = 0;
        if (f.Shape is CircleShape circle)
        {
            point = f.Body.GetWorldPoint(circle.Position);
            radius = ConvertUnits.ToDisplayUnits(circle.Radius);
            return true;
        }
        point = default;
        if (f.Shape is not PolygonShape poly || poly.Vertices.Count < 2) { return false; }
        var local = f.Body.GetLocalPoint(at);
        float best = float.PositiveInfinity;
        Vector2 a = poly.Vertices[^1];
        foreach (var b in poly.Vertices)
        {
            Vector2 edge = b - a;
            var p = a + edge * Math.Clamp(Vector2.Dot(local - a, edge) / Math.Max(1e-8f, edge.LengthSquared()), 0, 1);
            float d = Vector2.DistanceSquared(local, p);
            if (d < best) { point = p; best = d; }
            a = b;
        }
        point = f.Body.GetWorldPoint(point);
        return true;
    }
}

internal static class CollisionFilter
{
    internal static bool Pair(Fixture a, Fixture b)
    {
        if (a.IsSensor || b.IsSensor || !a.Body.Enabled || !b.Body.Enabled || a.Body == b.Body) { return false; }
        if (a.CollisionGroup != 0 && a.CollisionGroup == b.CollisionGroup) { return a.CollisionGroup > 0; }
        return (a.CollidesWith & b.CollisionCategories) != 0 && (b.CollidesWith & a.CollisionCategories) != 0;
    }

    internal static bool Blocks(AvoidanceAgent self, Fixture fixture, float top, float vertical)
    {
        if (fixture.IsSensor || !fixture.Body.Enabled || fixture.Body == self.Body) { return false; }
        if ((fixture.CollisionCategories & Physics.CollisionPlatform) != 0 &&
            (self.Actor.AnimController.IgnorePlatforms || vertical >= 0 || self.Position.Y < top)) { return false; }
        if (fixture.Body.UserData is Item item)
        {
            if (item.Removed || item.ParentInventory != null) { return false; }
            if (item.GetComponent<SelectiveColliderComponent>() is { } selective &&
                selective.collider?.FarseerBody == fixture.Body &&
                (!selective.ColliderEnabled || !selective.ShouldBlockCharacter(self.Actor))) { return false; }
        }
        foreach (var f in self.Body.FixtureList) { if (Pair(f, fixture)) { return true; } }
        return false;
    }
}
