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

    internal bool Intact => Barrier is Item item ? CanCut(item) :
        Barrier is Structure { Removed: false, HasBody: true, Indestructible: false,
            IsPlatform: false, StairDirection: Direction.None, Submarine.GodMode: false, Prefab.MinHealth: <= 0 } wall &&
        Section >= 0 && Section < wall.SectionCount &&
        !wall.Sections[Section].NoPhysicsBody && !wall.SectionBodyDisabled(Section);

    internal static bool CanCut(Item item) => item is { Removed:false, ParentInventory:null,
        Indestructible:false, InvulnerableToDamage:false, Condition: > 0, Prefab.DamagedByRepairTools:true }
        && item.Submarine?.GodMode != true;

    private static bool ClearsPassage(Item item, Body body, Character actor)
    {
        if (!CanCut(item) || !item.IsInteractable(actor) || !ClearsOnBreak(item,body)) { return false; }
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

    internal bool InReach(Character actor)
    {
        var from = actor.WorldPosition - Barrier.Submarine.Position;
        return Vector2.DistanceSquared(from,LocalPoint) <= 130 * 130 &&
            FirstWall(from,LocalPoint,actor) == Barrier &&
            (Barrier is not Structure wall ||
                wall.FindSectionIndex(ConvertUnits.ToDisplayUnits(Submarine.LastPickedPosition)) == Section);
    }
}

internal static partial class Navigator
{
    private static bool CanClearObstacle(AgentShape shape, QueryPolicy policy) =>
        NavigationSettings.ClearObstacles && policy.CanApproachBlockedDoors &&
        shape.Actor is { IsBot: true } && GameMain.NetworkMember is not { IsClient: true };

    // Require two ordinary routes on opposite sides of one solid section.
    // Neither leg may end at a locked door or at a partial route handoff.
    private static SteeringPath? ApproachWall(Vector2 start, Vector2 end, AgentShape shape,
        QueryPolicy policy, bool visibility, string reason, SteeringRequest request,
        (Face? Face, Vector2 Point)? projectedStart = null, (Face? Face, Vector2 Point)? projectedEnd = null)
    {
        var actor = shape.Actor!;
        var destination = Hull.FindHull(end)?.Submarine;
        if ((actor.CurrentHull?.Submarine ?? destination) is not { } sub ||
            destination != null && destination != sub ||
            actor.AIController is not HumanAIController ai ||
            ai.ObjectiveManager.GetActiveObjective() is not AIObjectiveGoTo { Target: { } goal } ||
            goal is Gap or Entity { Removed: true } || Vector2.DistanceSquared(goal.WorldPosition,end) > 16)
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
        // Find the opposite surface in the wall's physics frame, including
        // rotated structures and prefabs with an offset collision body.
        if (WallApproach.FirstWall(hit-normal*160,hit+normal*2,actor) != wall) { return null; }
        var opposite = ConvertUnits.ToDisplayUnits(Submarine.LastPickedPosition);
        var middle = (hit+opposite)*0.5f;
        var obstacle = new WallApproach(wall,section,middle);
        if (!obstacle.Intact || Vector2.Dot(target.Point-sub.Position-opposite,normal) >= 0) { return null; }

        var near = Project(hit-offset,normal);
        var far = Project(opposite-offset,-normal);
        if (near.Face == null || far.Face == null || near.Face == far.Face ||
            near.Face.Region.Key.Hull == null && far.Face.Region.Key.Hull == null ||
            far.Point.Y - near.Point.Y > 50 && near.Face.Mode == NavAction.Walk &&
            !QueryPolicy.BelowWater(near.Face.Region,near.Point))
        { return null; }
        var search = new WallSearch(sub,obstacle,goal,(source.Face,source.Point),(near.Face,near.Point),
            (far.Face,far.Point),(target.Face,target.Point));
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
                    Vector2.DistanceSquared(p-sub.Position,middle) < 110*110 &&
                    !ExteriorObstacles.SegmentBlocked(key,p,p,shape) &&
                    policy.AllowsApproach(face.Region,p));
        }
    }

    // A wall needs two independent, ordinary paths. Only the approach starts
    // at the actor. A far-side frontier cannot be handed to live steering.
    private sealed class WallSearch(Submarine sub, WallApproach obstacle, ISpatialEntity goal,
        (Face Face, Vector2 Point) source, (Face Face, Vector2 Point) near,
        (Face Face, Vector2 Point) far, (Face Face, Vector2 Point) target)
    {
        private bool beyondVerified;
        private RouteRecord? proof;
        private Vector2 actorPosition, destination, framePosition;

        internal bool Restore(Vector2 start, Vector2 delta, AgentShape shape, QueryPolicy policy)
        {
            if (!CanClearObstacle(shape,policy) || !obstacle.Intact || obstacle.Barrier.Submarine != sub ||
                shape.Actor?.AIController is not HumanAIController ai ||
                ai.ObjectiveManager.GetActiveObjective() is not AIObjectiveGoTo move || move.Target != goal ||
                goal is Entity { Removed: true } || ObstacleSteering.AlreadyTried(shape.Actor,obstacle.Barrier) ||
                Vector2.DistanceSquared(goal.WorldPosition,destination + delta) > 16 ||
                Vector2.DistanceSquared(start,actorPosition + delta) > 150 * 150 ||
                Vector2.DistanceSquared(sub.Position,framePosition + delta) > 0.01f ||
                proof?.ProofCurrent(policy.GapWidth) == false) { return false; }
            source.Point += delta;
            near.Point += delta;
            far.Point += delta;
            target.Point += delta;
            // The end filter belongs to the real goal, never the cutting point.
            return Valid(source.Face) && Valid(near.Face) && Valid(far.Face) && Valid(target.Face) &&
                policy.Endpoint(target.Face,target.Point,false) &&
                policy.AllowsApproach(near.Face.Region,near.Point) && policy.AllowsApproach(far.Face.Region,far.Point) &&
                (!beyondVerified || proof != null || DirectExit(shape,policy));

            bool Valid(Face face) => !face.Region.Obsolete && face.Region.Key.Hull?.Removed != true &&
                !face.Region.SwitchesChanged && face.Allows(shape);
        }

        private bool DirectExit(AgentShape shape, QueryPolicy policy)
        {
            var room = far.Face.Region;
            return room == target.Face.Region && room.Key.Hull != null && policy.PlainInterior &&
                !room.Blocked(far.Point,target.Point,shape) &&
                float.IsFinite(policy.DirectCost(new(room,far.Point),new(room,target.Point),checkWallExit:true));
        }

        internal SteeringPath? Search(Vector2 start, Vector2 end, AgentShape shape, QueryPolicy policy,
            string reason, SteeringRequest request, SuspendedSearch? resume = null)
        {
            policy.AllowSegments = false;
            if (!beyondVerified)
            {
                if (resume != null || !DirectExit(shape,policy))
                {
                    var beyond = resume == null
                        ? SearchRoute(far.Point,end,shape,policy,reason,false,sub,far,target,request)
                        : SearchCorridor(far.Point,end,shape,policy,reason,sub,far,target,request:request,resume:resume);
                    if (!Routes.TryGetValue(beyond,out var exit) || exit.IsApproach) { return null; }
                    if (exit.HasContinuation)
                    {
                        if (!suspended.TryGetValue(beyond,out var saved)) { return null; }
                        suspended.Remove(beyond);
                        var hold = new SteeringPath();
                        Add(hold,source.Face.Region,source.Point);
                        Routes.Add(hold,new(shape,[source.Face.Region],[],$"[Checking wall exit] {reason}")
                            { HasContinuation = true, TravelCost = 0 });
                        suspended.Add(hold,saved);
                        return Pause(hold,saved);
                    }
                    if (exit.BrokenFooting(beyond)) { return null; }
                    proof = exit;
                }
                beyondVerified = true;
                resume = null;
            }

            string label = $"Approach wall {obstacle.Barrier.ID}/{obstacle.Section} ({reason})";
            var path = resume == null
                ? SearchRoute(start,near.Point,shape,policy,label,false,sub,source,near,request)
                : SearchCorridor(start,near.Point,shape,policy,label,sub,source,near,request:request,resume:resume);
            if (!Routes.TryGetValue(path,out var route) || route.IsApproach) { return null; }
            if (route.HasContinuation)
            { return suspended.TryGetValue(path,out var saved) ? Pause(path,saved) : null; }
            route.BlockedWall = obstacle;
            return path;

            SteeringPath Pause(SteeringPath pending, SuspendedSearch state)
            {
                actorPosition = start;
                destination = end;
                framePosition = sub.Position;
                state.Wall = this;
                return pending;
            }
        }
    }
}
