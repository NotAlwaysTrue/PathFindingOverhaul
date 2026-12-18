using Barotrauma;
using FarseerPhysics;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal readonly record struct ExteriorApproach(IDamageable Obstacle, Body Body, Vector2 InitialContact)
{
    private readonly Vector2 localContact = Body.GetLocalPoint(ConvertUnits.ToSimUnits(InitialContact));
    internal Vector2 Contact => ConvertUnits.ToDisplayUnits(Body.GetWorldPoint(localContact));
    internal float Health => Obstacle.Health;
    internal static IDamageable? Target(Level level, Body body) =>
        body.UserData is LevelObject { Prefab.TakeLevelWallDamage:true } obj
            ? obj : level.ExtraWalls.Find(w => w.Body == body) as DestructibleLevelWall;
    internal bool Intact => Health > 0 && Body is { Enabled:true, World:not null } &&
        Obstacle is not DestructibleLevelWall { Destroyed:true } &&
        Vector2.DistanceSquared(InitialContact,Contact) < 32*32;

    internal static Body? FirstBody(Vector2 start, Vector2 end) =>
        Submarine.PickBody(ConvertUnits.ToSimUnits(start),ConvertUnits.ToSimUnits(end),
            collisionCategory: Physics.CollisionLevel | Physics.CollisionWall,
            customPredicate: f => !f.IsSensor && (f.CollidesWith & Physics.CollisionCharacter) != 0);

    internal bool HasLine(Character actor) => Intact && actor.Submarine == null && actor.AnimController.InWater &&
        FirstBody(actor.WorldPosition,Vector2.Lerp(actor.WorldPosition,Contact,1.05f)) == Body;
}

internal static partial class Navigator
{
    // Searching the connected ocean can exhaust the face budget outside a
    // sealed cave. This fallback uses only a bounded, direct clearance test.
    private static SteeringPath? ApproachExterior(Vector2 start, Vector2 end, AgentShape shape,
        QueryPolicy policy, string reason)
    {
        var actor = shape.Actor!;
        if (!actor.AnimController.InWater || Level.Loaded is not { } level ||
            actor.AIController is not HumanAIController ai ||
            ai.ObjectiveManager.GetActiveObjective() is not AIObjectiveGoTo { Target: { } goal } ||
            Vector2.DistanceSquared(goal.WorldPosition,end) > 16 ||
            Vector2.DistanceSquared(start,end) > Level.GridCellSize * Level.GridCellSize * 4 ||
            ExteriorApproach.FirstBody(start,end) is not { } body) { return null; }
        var contact = ConvertUnits.ToDisplayUnits(Submarine.LastPickedPosition);
        var normal = Submarine.LastPickedNormal;
        var blocker = ExteriorApproach.Target(level,body);
        if (blocker is not { Health: > 0 } || ReferenceEquals(goal,blocker) ||
            ObstacleSteering.AlreadyTried(actor,blocker) ||
            !ExteriorObstacles.ClearWithoutBody(start,end,shape,body)) { return null; }

        var world = NavigationWorld.Instance;
        var obstacle = new ExteriorApproach(blocker,body,contact);
        // At the ice the swimmer's clearance box can overlap the surface.
        // No movement is needed in reach. The full crossing was checked above.
        var near = contact + normal*(shape.High.Length()+22);
        var point = Vector2.DistanceSquared(start,contact) <= Vector2.DistanceSquared(near,contact) &&
            obstacle.HasLine(actor) ? start : near;
        var tiles = new List<Region>();
        if (point != start && !world.SegmentFits(start,point,shape,tiles)) { return null; }
        var origin = world.Geometry(RegionKey.Ocean(start),shape);
        var approach = world.Geometry(RegionKey.Ocean(point),shape);
        var destination = world.Geometry(RegionKey.Ocean(end),shape);
        if (!policy.Endpoint(origin,start,true) || !policy.Endpoint(destination,end,false) ||
            !policy.AllowsApproach(approach,point)) { return null; }
        float cost = policy.Step(new(origin,start),new(approach,point));
        if (!float.IsFinite(cost)) { return null; }
        var path = new SteeringPath { Cost = cost };
        Add(path,origin,start);
        Add(path,approach,point);
        Routes.Add(path,new(shape,tiles.Append(origin).Append(approach).Distinct().ToArray(),[],
            $"[Approach exterior obstacle] {reason}") { BlockedExterior = obstacle, TravelCost = cost });
        return path;
    }
}
