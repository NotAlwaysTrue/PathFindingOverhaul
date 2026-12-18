using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal readonly record struct WallApproach(MapEntity Barrier, int Section, Vector2 LocalPoint)
{
    // The game's cutter can contact a neighbouring section first. Start
    // the shared deadline on damage anywhere on this structure.
    internal double Damage
    {
        get
        {
            if (Barrier is Item item) { return -item.Condition; }
            double total = 0;
            foreach (var section in ((Structure)Barrier).Sections) { total += section.damage; }
            return total;
        }
    }

    internal bool Intact => Barrier is Item item ? CanBreak(item) :
        Barrier is Structure { Removed: false, HasBody: true, Indestructible: false,
            IsPlatform: false, StairDirection: Direction.None, Submarine.GodMode: false, Prefab.MinHealth: <= 0 } wall &&
        Section >= 0 && Section < wall.SectionCount &&
        !wall.Sections[Section].NoPhysicsBody && !wall.SectionBodyDisabled(Section);

    // The public query's cutting capability still only promises a cutter.
    internal static bool CanCut(Item item) => CanBreak(item) && item.Prefab.DamagedByRepairTools;

    internal static bool CanBreak(Item item) => item is { Removed:false, ParentInventory:null,
        Indestructible:false, InvulnerableToDamage:false, Condition: > 0 } && item.Submarine?.GodMode != true &&
        (item.Prefab.DamagedByRepairTools || item.Prefab.DamagedByMeleeWeapons ||
         item.Prefab.DamagedByProjectiles || item.Prefab.DamagedByExplosions);

    private static bool ClearsPassage(Item item, Body body, Character actor)
    {
        if (!CanBreak(item) || !item.IsInteractable(actor) || !ClearsOnBreak(item,body)) { return false; }
        if (item.GetComponent<SelectiveColliderComponent>() is { } gate && gate.collider?.FarseerBody == body)
        { return gate.ColliderEnabled && gate.ShouldBlockCharacter(actor); }
        return true;
    }

    internal static bool ClearsOnBreak(Item item, Body body)
    {
        if (item.GetComponent<Door>() != null) { return false; }
        if (item.GetComponent<SelectiveColliderComponent>() is { } gate && gate.collider?.FarseerBody == body)
        { return gate.DisableColliderIfBroken; }
        if (body.BodyType != BodyType.Static || item.body?.FarseerBody != body) { return false; }
        // A generic item's zero condition does not normally remove its body.
        foreach (var component in item.GetComponents<ItemComponent>())
        {
            foreach (var effect in component.GetStatusEffectsOfType(ActionType.OnBroken))
            {
                if (effect.removeItem && effect.TargetTypes.HasFlag(StatusEffect.TargetType.This)) { return true; }
            }
        }
        return false;
    }

    internal static MapEntity? FirstWall(Vector2 from, Vector2 to, Character actor)
    {
        var body = Submarine.PickBody(ConvertUnits.ToSimUnits(from),ConvertUnits.ToSimUnits(to),
            collisionCategory: Physics.CollisionWall | Physics.CollisionItemBlocking | Physics.CollisionItem | Physics.CollisionCharacter,
            customPredicate: f => !f.IsSensor && (f.CollidesWith & Physics.CollisionCharacter) != 0 &&
                f.Body.UserData is Item or Structure &&
                (f.Body.UserData is not Structure s || !s.IsPlatform && s.StairDirection == Direction.None));
        if (body?.UserData is Item item && ClearsPassage(item,body,actor)) { return item; }
        return body?.UserData as Structure;
    }

    internal bool HasLine(Character actor)
    {
        var from = actor.WorldPosition - Barrier.Submarine.Position;
        return FirstWall(from,LocalPoint,actor) == Barrier &&
            (Barrier is not Structure wall ||
                wall.FindSectionIndex(ConvertUnits.ToDisplayUnits(Submarine.LastPickedPosition)) == Section);
    }
}

internal static partial class Navigator
{
    private static bool CanClearObstacle(AgentShape shape, QueryPolicy policy) =>
        NavigationSettings.ClearObstacles && policy.CanApproachBlockedDoors &&
        shape.Actor is { IsBot: true } && GameMain.NetworkMember is not { IsClient: true };

    private static ISpatialEntity? ObstacleGoal(AgentShape shape, QueryPolicy policy, Vector2 end) =>
        CanClearObstacle(shape,policy) && shape.Actor?.AIController is HumanAIController ai &&
        ai.ObjectiveManager.GetActiveObjective() is AIObjectiveGoTo { Target: { } goal } &&
        goal is not (Gap or Entity { Removed: true }) && Vector2.DistanceSquared(goal.WorldPosition,end) <= 16
            ? goal : null;

    // Only the actor-side approach is required. The next obstacle is unknown
    // until this one opens and a new search starts in the updated geometry.
    private static SteeringPath? ApproachWall(Vector2 start, Vector2 end, AgentShape shape,
        QueryPolicy policy, bool visibility, string reason, SteeringRequest request,
        (Face? Face, Vector2 Point)? projectedStart = null, (Face? Face, Vector2 Point)? projectedEnd = null)
    {
        var actor = shape.Actor!;
        var destination = Hull.FindHull(end)?.Submarine;
        if ((actor.CurrentHull?.Submarine ?? destination) is not { } sub ||
            destination != null && destination != sub ||
            ObstacleGoal(shape,policy,end) is not { } goal)
        { return null; }

        var source = projectedStart ?? Endpoint(start,shape,actor.CurrentHull,policy,true,visibility,preferred:sub);
        var target = projectedEnd ?? Endpoint(end,shape,null,policy,false,visibility,preferred:sub,requireReachability:false);
        if (source.Face == null || target.Face == null) { return null; }
        var from = source.Point-sub.Position;
        var to = target.Point-sub.Position;
        // A ray through an existing hole can clear the center but clip a
        // shoulder. Only widen that same opening, never a parallel wall.
        var offset = Vector2.Zero;
        var wall = WallApproach.FirstWall(from,to,actor);
        if (wall == null)
        {
            var delta = to-from;
            var side = Math.Abs(delta.X) > Math.Abs(delta.Y)
                ? Vector2.UnitY*(shape.Top-1) : Vector2.UnitX*(shape.Right-1);
            offset = side;
            wall = WallApproach.FirstWall(from+side,to+side,actor);
            if (wall == null) { offset = -side; wall = WallApproach.FirstWall(from-side,to-side,actor); }
        }
        if (wall == null || wall.Submarine != sub || goal == wall) { return null; }
        var hit = ConvertUnits.ToDisplayUnits(Submarine.LastPickedPosition);
        var normal = Submarine.LastPickedNormal;
        int section = wall is Structure structure ? structure.FindSectionIndex(hit) : -1;
        if (ObstacleSteering.AlreadyTried(actor,wall)) { return null; }
        if (offset != Vector2.Zero && (wall is not Structure pierced ||
            !pierced.SectionBodyDisabled(pierced.FindSectionIndex(hit-offset)))) { return null; }
        // Aim just inside the first surface. A reverse ray could hit the
        // next barrier instead, even when the current section is cuttable.
        var contact = hit - normal*2;
        var obstacle = new WallApproach(wall,section,contact);
        if (!obstacle.Intact) { return NoPath($"Cannot clear obstacle {wall.ID}"); }
        if (Vector2.Dot(to-contact,normal) >= 0) { return null; }

        var near = Project(hit-offset,normal);
        if (near.Face == null) { return null; }
        var search = new WallSearch(sub,obstacle,goal,(source.Face,source.Point),(near.Face,near.Point),
            (target.Face,target.Point));
        return search.Search(start,end,shape,policy,reason,request);

        (Face? Face, Vector2 Point) Project(Vector2 surface, Vector2 side)
        {
            var extent = Math.Abs(side.X)*shape.Right + Math.Abs(side.Y)*shape.Top;
            var point = surface + side*(extent+8) + sub.Position;
            var world = NavigationWorld.Instance;
            var room = Hull.FindHull(point);
            if (room != null && room.Submarine != sub) { return default; }
            var key = room != null ? RegionKey.Room(room) : world.OpenWaterKey(point,shape,sub);
            return world.Geometry(key,shape).ProjectFor(shape,point,80,
                (face,p) => Vector2.Dot(p-sub.Position-surface,side) > 0 &&
                    !ExteriorObstacles.SegmentBlocked(key,p,p,shape) &&
                    policy.AllowsApproach(face.Region,p));
        }
    }

    private sealed class WallSearch(Submarine sub, WallApproach obstacle, ISpatialEntity goal,
        (Face Face, Vector2 Point) source, (Face Face, Vector2 Point) near,
        (Face Face, Vector2 Point) target)
    {
        private Vector2 actorPosition, destination, framePosition;

        private readonly Dictionary<Region,(bool[] Bits,Vector2 Offset,float Rotation)> switches = new();

        internal bool Restore(Vector2 start, Vector2 delta, AgentShape shape, QueryPolicy policy, bool visibility)
        {
            if (!CanClearObstacle(shape,policy) || !obstacle.Intact || obstacle.Barrier.Submarine != sub ||
                shape.Actor?.AIController is not HumanAIController ai ||
                ai.ObjectiveManager.GetActiveObjective() is not AIObjectiveGoTo move || move.Target != goal ||
                goal is Entity { Removed: true } || ObstacleSteering.AlreadyTried(shape.Actor,obstacle.Barrier) ||
                Vector2.DistanceSquared(goal.WorldPosition,destination + delta) > 16 ||
                Vector2.DistanceSquared(start,actorPosition + delta) > 150 * 150 ||
                Vector2.DistanceSquared(sub.Position,framePosition + delta) > 0.01f) { return false; }
            source.Point += delta;
            near.Point += delta;
            target.Point += delta;
            // The end filter belongs to the real goal, never the cutting point.
            return Valid(source.Face) && Valid(near.Face) && Valid(target.Face) &&
                ValidStoredDestination(target.Face,target.Point,shape,policy,destination + delta,visibility) &&
                policy.AllowsApproach(near.Face.Region,near.Point);

            bool Valid(Face face) => face.Region.Active &&
                switches.TryGetValue(face.Region, out var state) && face.Region.MatchSwitches(state.Bits) &&
                Region.SamePose(state.Offset,face.Region.Offset,delta,state.Rotation,face.Region.Rotation,face.Region.Active) &&
                face.Allows(shape);
        }

        internal SteeringPath? Search(Vector2 start, Vector2 end, AgentShape shape, QueryPolicy policy,
            string reason, SteeringRequest request, SuspendedSearch? resume = null)
        {
            policy.AllowSegments = false;
            string label = $"Approach wall {obstacle.Barrier.ID}/{obstacle.Section} ({reason})";
            var path = resume == null
                ? SearchRoute(start,near.Point,shape,policy,label,false,sub,source,near,request)
                : SearchCorridor(start,near.Point,shape,policy,label,sub,source,near,request:request,resume:resume);
            if (!Routes.TryGetValue(path,out var route) || route.IsApproach) { return null; }
            if (route.HasContinuation)
            {
                if (!suspended.TryGetValue(path,out var saved)) { return null; }
                actorPosition = start;
                destination = end;
                framePosition = sub.Position;
                foreach (var face in new[] { source.Face, near.Face, target.Face })
                { switches[face.Region] = (face.Region.CaptureSwitches(),face.Region.Offset,face.Region.Rotation); }
                saved.Wall = this;
            }
            else { route.BlockedWall = obstacle; }
            return path;
        }
    }
}
