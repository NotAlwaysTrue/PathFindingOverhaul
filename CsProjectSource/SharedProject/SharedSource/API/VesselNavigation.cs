using Barotrauma;
using FarseerPhysics;
using FarseerPhysics.Collision;
using FarseerPhysics.Collision.Shapes;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

public enum VesselQueryStatus { NotReady, Success, Unreachable, NoFeasibleVelocity, BudgetExceeded, InvalidInput, WrongThread }

public readonly record struct VesselRouteResult(VesselQueryStatus Status, IReadOnlyList<Vector2> Points, float Cost);
public readonly record struct VesselAvoidanceOptions(float Horizon, float MaxSpeed, float MaxAcceleration, float Margin = 0);
public readonly record struct VesselAvoidanceResult(VesselQueryStatus Status, Vector2 Velocity, float TimeToCollision, Entity? Blocker);

/// <summary>Read-only navigation queries. World display units and seconds. Call on the simulation thread.</summary>
public static class VesselNavigation
{
    private static int owner;
    private static PathFinder? finder;
    internal static void BindThread() => owner = Environment.CurrentManagedThreadId;
    internal static void Reset() { finder = null; owner = 0; }
    private static bool Valid(Vector2 v) => float.IsFinite(v.LengthSquared()) && Math.Abs(v.X) < 1e8f && Math.Abs(v.Y) < 1e8f;
    internal static VesselQueryStatus Entry(bool available) =>
        available ? VesselQueryStatus.Success : VesselQueryStatus.BudgetExceeded;
    internal static VesselQueryStatus Failure(SteeringPath path) =>
        Navigator.BudgetExceeded(path) ? VesselQueryStatus.BudgetExceeded : VesselQueryStatus.Unreachable;
    internal static float ArcMargin(Vector2 initial, Vector2 final, float dt) =>
        (final - initial).Length() * dt / 8;
    internal static float Reach(float own, float other, float horizon, float margin) =>
        2 * Math.Max(own,other) * horizon + margin + 100;

    private static VesselQueryStatus Check(Submarine sub, Vector2 target)
    {
        if (owner == 0) { return VesselQueryStatus.NotReady; }
        if (Environment.CurrentManagedThreadId != owner) { return VesselQueryStatus.WrongThread; }
        if (sub == null || sub.Removed || !Valid(target)) { return VesselQueryStatus.InvalidInput; }
        if (!NavigationWorld.Instance.Frozen || Level.Loaded == null) { return VesselQueryStatus.NotReady; }
        return Entry(FrameBudget.Available);
    }

    public static VesselRouteResult FindRoute(Submarine vessel, Vector2 destinationWorld)
    {
        var status = Check(vessel, destinationWorld);
        if (status != VesselQueryStatus.Success) { return new(status, Array.Empty<Vector2>(), float.PositiveInfinity); }
        finder ??= new PathFinder([], false);
        var shape = AgentShape.ForVessel(vessel);
        var path = Navigator.Find(finder, ConvertUnits.ToSimUnits(vessel.WorldPosition), ConvertUnits.ToSimUnits(destinationWorld),
            null, 0, null, null, null, 0, null, false, "External helm", shape);
        if (path.Unreachable || path.Nodes.Count == 0)
        { return new(Failure(path), Array.Empty<Vector2>(), float.PositiveInfinity); }
        return new(status, Array.AsReadOnly(path.Nodes.Select(n => n.WorldPosition).ToArray()), path.Cost);
    }

    public static bool CanTraverse(Submarine vessel, Vector2 fromWorld, Vector2 toWorld) =>
        CheckTraversal(vessel, fromWorld, toWorld) == VesselQueryStatus.Success;

    public static VesselQueryStatus CheckTraversal(Submarine vessel, Vector2 fromWorld, Vector2 toWorld)
    {
        var status = Check(vessel, toWorld);
        if (!Valid(fromWorld)) return VesselQueryStatus.InvalidInput;
        if (status != VesselQueryStatus.Success) return status;
        using var timing = new SimulationTime.Section();
        return NavigationWorld.Instance.SegmentFits(fromWorld, toWorld, AgentShape.ForVessel(vessel))
            ? VesselQueryStatus.Success : VesselQueryStatus.Unreachable;
    }

    public static VesselAvoidanceResult QueryAvoidance(Submarine vessel, Vector2 preferredVelocity, VesselAvoidanceOptions options)
    {
        var status = Check(vessel, preferredVelocity);
        if (!(options.Horizon > 0 && options.MaxSpeed > 0 && options.MaxAcceleration >= 0 && options.Margin >= 0) ||
            !float.IsFinite(options.MaxAcceleration + options.Margin + options.MaxSpeed + options.Horizon) ||
            options.MaxSpeed * options.Horizon + options.Margin > 1e6f)
        { status = VesselQueryStatus.InvalidInput; }
        if (status != VesselQueryStatus.Success) { return new(status, Vector2.Zero, float.PositiveInfinity, null); }
        using var timing = new SimulationTime.Section();
        var prediction = new Prediction(vessel, options);
        Vector2 current = ConvertUnits.ToDisplayUnits(vessel.Velocity);
        float change = options.MaxAcceleration * options.Horizon;
        var desired = preferredVelocity.ClampLength(options.MaxSpeed);
        var best = current;
        float score = float.PositiveInfinity;
        float collision = prediction.Trace(current, desired, out Entity? blocker);
        void Consider(Vector2 candidate)
        {
            var reachable = current + (candidate - current).ClampLength(change);
            float error = Vector2.DistanceSquared(reachable, desired);
            if (error >= score || reachable.LengthSquared() > options.MaxSpeed * options.MaxSpeed + 0.1f) { return; }
            if (float.IsFinite(prediction.Trace(current, reachable, out _))) { return; }
            score = error; best = reachable;
        }
        Consider(desired);
        if (float.IsPositiveInfinity(score))
        {
            Consider(Vector2.Zero);
            Consider(current);
            float angle = MathF.Atan2(desired.Y, desired.X);
            for (int i = 0; i < 24; i++)
            {
                float turn = angle + i * MathF.Tau / 24;
                var v = new Vector2(MathF.Cos(turn), MathF.Sin(turn)) * options.MaxSpeed;
                Consider(v); Consider(v * 0.5f);
                if (!SimulationTime.HasTime) { return new(VesselQueryStatus.BudgetExceeded, current, collision, blocker); }
            }
        }
        return new(float.IsFinite(score) ? VesselQueryStatus.Success : VesselQueryStatus.NoFeasibleVelocity, best, collision, blocker);
    }

    // Retain each docked member's fixtures. Boxes only reject distant pairs.
    private sealed class Prediction
    {
        private readonly record struct Part(Vector2 Center, AgentShape Box, Vector2[] Points, Fixture Fixture);
        private readonly record struct Obstacle(Vector2[] Points, Vector2 Velocity, Fixture Fixture);
        private readonly List<Part> parts = [];
        private readonly List<Obstacle> obstacles = [];
        private readonly VesselAvoidanceOptions options;
        private readonly Submarine vessel;
        internal Prediction(Submarine sub, VesselAvoidanceOptions o)
        {
            vessel = sub; options = o;
            Vector2 lo = new(float.PositiveInfinity), hi = new(float.NegativeInfinity);
            foreach (var member in Submarine.Loaded)
            {
                if (!sub.IsConnectedTo(member) || member.Removed || member.PhysicsBody?.FarseerBody is not { Enabled: true } body) { continue; }
                foreach (var f in body.FixtureList)
                {
                    if (f.IsSensor || Outline(f) is not { Length: > 0 } vertices) { continue; }
                    Vector2 low = vertices[0], high = low;
                    foreach (var p in vertices) { low = Vector2.Min(low, p); high = Vector2.Max(high, p); }
                    Vector2 half = (high - low) * 0.5f + new Vector2(o.Margin);
                    int x = (int)MathF.Ceiling(half.X), y = (int)MathF.Ceiling(half.Y);
                    parts.Add(new((high + low) * 0.5f, new(-x, -y, x, y, false, sub), vertices, f));
                    lo = Vector2.Min(lo, low); hi = Vector2.Max(hi, high);
                }
            }
            if (parts.Count == 0) { return; }
            float fastest = 0;
            float reach = Math.Max(o.MaxSpeed, ConvertUnits.ToDisplayUnits(sub.Velocity).Length());
            foreach (var other in GameMain.World.BodyList)
            {
                if (other.Enabled) { fastest = Math.Max(fastest, ConvertUnits.ToDisplayUnits(other.LinearVelocity).Length()); }
            }
            var pad = new Vector2(Reach(reach, fastest, o.Horizon, o.Margin));
            var box = new AABB(ConvertUnits.ToSimUnits(lo - pad), ConvertUnits.ToSimUnits(hi + pad));
            GameMain.World.QueryAABB(Visit, ref box);
        }

        private bool Visit(Fixture f)
        {
            if (f.IsSensor || !f.Body.Enabled || f.Body.UserData is Submarine sub && vessel.IsConnectedTo(sub) ||
                f.Body.UserData is Item { Submarine: not null } or Structure { Submarine: not null }) { return true; }
            if (Outline(f) is { } points)
            { obstacles.Add(new(points, ConvertUnits.ToDisplayUnits(f.Body.LinearVelocity), f)); }
            return true;
        }

        private static Vector2[]? Outline(Fixture f)
        {
            if (f.Shape is PolygonShape p)
            { return p.Vertices.Select(v => ConvertUnits.ToDisplayUnits(f.Body.GetWorldPoint(v))).ToArray(); }
            if (f.Shape is not CircleShape circle) { return null; }
            Vector2 center = ConvertUnits.ToDisplayUnits(f.Body.GetWorldPoint(circle.Position));
            float radius = ConvertUnits.ToDisplayUnits(circle.Radius) / MathF.Cos(MathF.PI / 12);
            var ring = new Vector2[12];
            for (int i = 0; i < ring.Length; i++)
            {
                float t = i * MathF.Tau / ring.Length;
                ring[i] = center + new Vector2(MathF.Cos(t), MathF.Sin(t)) * radius;
            }
            return ring;
        }

        internal float Trace(Vector2 initial, Vector2 target, out Entity? blocker)
        {
            blocker = null;
            if (parts.Count == 0) { return 0; }
            float earliest = float.PositiveInfinity;
            float dt = options.Horizon / 6;
            Vector2 velocity = initial, offset = Vector2.Zero;
            for (int i = 0; i < 6 && i * dt < earliest; i++)
            {
                Vector2 next = velocity + (target - velocity).ClampLength(options.MaxAcceleration * dt);
                Vector2 end = offset + (velocity + next) * (0.5f * dt);
                // A constant acceleration arc deviates from its chord by at most |dv| * dt / 8.
                float error = ArcMargin(velocity,next,dt);
                foreach (var o in obstacles)
                {
                    Vector2 startPos = offset - o.Velocity * (i * dt), endPos = end - o.Velocity * ((i + 1) * dt);
                    foreach (var part in parts)
                    {
                        if (!CollisionFilter.Pair(part.Fixture, o.Fixture) ||
                            error == 0 && !ExteriorObstacles.SweptBoxIntersects(o.Points, part.Center + startPos, part.Center + endPos, part.Box, out _) ||
                            !ConvexSweep.Hit(part.Points, o.Points, startPos, endPos, options.Margin + error, out var hit)) { continue; }
                        float time = (i + hit) * dt;
                        if (time >= earliest) { continue; }
                        earliest = time; blocker = o.Fixture.Body.UserData as Entity ?? o.Fixture.UserData as Entity;
                    }
                }
                velocity = next; offset = end;
            }
            return earliest;
        }
    }
}