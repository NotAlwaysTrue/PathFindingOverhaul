using Barotrauma;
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
            if (!Submarine.RectContains(hull.WorldRect, b) || b.Y > hull.WorldSurface) { return false; }
            return !NavigationWorld.Instance.Geometry(RegionKey.Room(hull), shape).Blocked(a, b, shape, NavAction.Swim);
        }
        return !ExteriorObstacles.Blocked(a, b, shape) &&
            !NavigationWorld.Instance.OceanClearanceBlocked(a, b, shape, null);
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
