using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal readonly record struct RouteStep(WayPoint Target, NavAction Action, Entity? Interaction, bool RequiresCrouch = false,
    Structure? DropSurface = null, VerticalDirection Direction = VerticalDirection.None,
    bool ForcedDrop = false, bool OntoPlatform = false, int StepDirection = 0)
{
    internal bool WalksOnFloor => DropSurface == null && Action is NavAction.Walk or NavAction.Ascend or NavAction.Drop;
}

internal sealed class RouteRecord(AgentShape shape, Region[] regions, Gap[] gaps, string reason, Door? blockedDoor = null,
    Dictionary<WayPoint, PlatformDrop>? platformDrops = null, Dictionary<WayPoint,Portal>? swimPassages = null)
{
    internal string Reason { get; } = reason;
    internal AgentShape Shape => shape;
    internal Door? BlockedDoor => blockedDoor;
    internal Gap? BlockedStack { get; init; }
    internal WallApproach? BlockedWall { get; set; }
    internal ExteriorApproach? BlockedExterior { get; set; }
    internal ObstacleTool? ApproachTool { get; set; }
    internal bool IsApproach => blockedDoor != null || BlockedWall != null || BlockedExterior != null;
    internal bool HasContinuation { get; init; }
    internal Gap? TurnGap { get; init; }
    // SteeringPath.Cost also includes the accumulated heuristic for vanilla path switching.
    internal float TravelCost { get; init; } = float.PositiveInfinity;
    internal int RegionCount => regions.Length;

    // Both flights must end on the same side of the stairwell, at the
    // landing. Crossing stairs and consecutive flights in a line don't turn.
    private bool SwitchbackAt(WayPoint node)
    {
        if (node.Stairs is not { Removed: false, IsDisabled: false } stair || node.CurrentHull is not Hull hull ||
            RegionFor(RegionKey.Room(hull)) is not Region room) { return false; }
        var point = room.ToLocal(node.WorldPosition);
        bool right = node.Position.X > stair.Position.X;
        // Include the short connections from tread ends to the deck.
        const float reach = 48;
        foreach (var (other, run) in room.StairRuns)
        {
            if (other.StairDirection == stair.StairDirection || other.Removed || other.IsDisabled ||
                (node.Position.X > other.Position.X) != right) { continue; }
            if (Vector2.DistanceSquared(point,right ? run.B : run.A) <= reach * reach) { return true; }
        }
        return false;
    }

    // The hull boundary can be on either side of the frame. Leave enough
    // space for the collider, unless the order itself is in the doorway.
    internal static bool PendingDoorEntry(Character actor, OrderTarget target)
    {
        if (actor.CurrentHull is not Hull from || target.Hull is not Hull to ||
            from.Submarine != to.Submarine || actor.AnimController.InWater) { return false; }
        foreach (var gap in to.ConnectedGaps)
        {
            if (gap is not { IsHorizontal: true, IsDisabled: false, ConnectedDoor: Door door } ||
                !gap.linkedTo.Contains(from)) { continue; }
            var offset = actor.WorldPosition - door.Item.WorldPosition;
            if (Math.Abs(offset.Y) > door.Item.Rect.Height * 0.5f) { continue; }
            float goal = target.WorldPosition.X - door.Item.WorldPosition.X;
            float clearance = door.Item.Rect.Width * 0.5f + ConvertUnits.ToDisplayUnits(actor.AnimController.Collider.Radius);
            if (Math.Abs(goal) > 12 && Math.Sign(goal) * offset.X < Math.Min(clearance,Math.Abs(goal) - 12))
            { return true; }
        }
        return false;
    }

    // A short wait order can be inside the arrival radius while the bot
    // is still on the stairs, on the wrong side of the open room boundary.
    internal bool PendingOrderEntry(Character actor, SteeringPath path, bool wait)
    {
        if (PendingRampEntry(actor,path)) { return true; }
        if (!wait || actor.AnimController.InWater || path.Unreachable || HasContinuation || IsApproach || path.Nodes.Count < 2 ||
            path.Nodes[^1] is { IsInWater: true } or { Ladders: not null } or { ConnectedGap: not null } ||
            actor.CurrentHull is not Hull from || path.Nodes[^1].CurrentHull is not Hull to ||
            from == to || actor.Submarine != to.Submarine) { return false; }
        for (int i = path.Nodes.Count - 2; i >= 0; i--)
        {
            var node = path.Nodes[i];
            if (node.Stairs == null || node.Ladders != null || node.IsInWater) { return false; }
            if (node.CurrentHull == to && node.ConnectedGap == null) { continue; }
            return node.ConnectedGap is { IsHorizontal: true, ConnectedDoor: null, ConnectedWall: null, Open: >= 1 } gap &&
                gap.linkedTo.Contains(from) && gap.linkedTo.Contains(to) && SwitchbackAt(node);
        }
        return false;
    }

    // Momentum can carry a descending bot past the turn onto the outgoing
    // deck. Don't send it back up to the missed stair waypoint.
    internal bool AdvancePastSwitchback(Character actor, HumanoidAnimController anim, SteeringPath path)
    {
        if (!anim.OnGround || anim.Stairs != null || actor.CurrentHull is not Hull deck ||
            path.CurrentNode is not { Stairs: not null, CurrentHull: not null } current ||
            current.Submarine != actor.Submarine || ActivePlatformDrop != null ||
            anim.floorFixture?.Body.UserData is not Structure { StairDirection: Direction.None } floor ||
            floor.Submarine != actor.Submarine ||
            Math.Abs(anim.Collider.LinearVelocity.Y) >= PlatformDrop.ReleaseSpeed(anim) ||
            // A path refreshed in midair may start at deck height before the collider settles.
            current.Position.Y < actor.Position.Y - Region.WalkBandHalfHeight ||
            RegionFor(RegionKey.Room(deck)) is not Region room) { return false; }

        for (int i = path.CurrentIndex; i < Steps.Length; i++)
        {
            var step = Steps[i];
            var node = step.Target;
            if (node.Submarine != actor.Submarine || node.IsInWater || node.Ladders != null ||
                node.CurrentHull != current.CurrentHull && node.CurrentHull != deck ||
                node.ConnectedDoor != null || step.RequiresCrouch || step.DropSurface is { IsPlatform: true } ||
                node.ConnectedGap is { } gap && (!gap.IsHorizontal || gap.Open < 1 ||
                    gap.ConnectedWall != null || !gap.linkedTo.Contains(deck) || !gap.linkedTo.Contains(current.CurrentHull))) { return false; }
            if (node.Stairs != null) { continue; }
            if (i == path.CurrentIndex || node.CurrentHull != deck || node.ConnectedGap != null) { return false; }
            var exit = Steps[i - 1].Target;
            var start = actor.WorldPosition;
            var end = node.WorldPosition;
            if (Math.Abs(end.Y - start.Y) > Region.WalkBandHalfHeight ||
                Math.Abs(exit.WorldPosition.Y - end.Y) > Region.WalkBandHalfHeight ||
                (start.X - exit.WorldPosition.X) * (end.X - start.X) < 0 ||
                !SwitchbackAt(exit) || room.Blocked(start,end,shape) ||
                !room.CoversWalkingSegment(start,end,actor:actor)) { return false; }
            path.SkipToNode(i);
            return true;
        }
        return false;
    }

    // A short final subdivision can fit completely inside GoTo's arrival
    // radius. Require crossing its open seam for a point on a compressed ramp.
    private bool PendingRampEntry(Character actor, SteeringPath path)
    {
        if (HasContinuation || IsApproach || path.Nodes.Count == 0 ||
            path.Nodes[^1] is not { CurrentHull: Hull room } end ||
            actor.CurrentHull == room || actor.CurrentHull == null ||
            RegionFor(RegionKey.Room(room)) is not Region region || !region.Restricted ||
            !region.NearRamp(region.ToLocal(end.WorldPosition))) { return false; }
        foreach (var gap in room.ConnectedGaps)
        {
            if (gap.IsHorizontal && gap.ConnectedDoor == null && gap.ConnectedWall == null &&
                gap.linkedTo.Contains(actor.CurrentHull)) { return true; }
        }
        return false;
    }
    private int progressIndex = -1;
    private float progressDistance;
    private double lastProgress;

    // Don't let the periodic steering refresh replace a moving segment with
    // another one starting under the actor. Still allow recovery when stuck.
    internal bool ContinueSegment(SteeringPath path, Character actor)
    {
        const float handoffDistance = 150, progressStep = 20;
        const double stallSeconds = 2;
        if (path.CurrentNode is not WayPoint node) { return false; }
        float distance = Vector2.Distance(actor.WorldPosition,node.WorldPosition);
        // The last walking edge can span a whole room.
        if (path.IsAtEndNode && distance <= handoffDistance) { return false; }
        if (progressIndex != path.CurrentIndex || progressDistance - distance > progressStep)
        {
            progressIndex = path.CurrentIndex;
            progressDistance = distance;
            lastProgress = Timing.TotalTime;
        }
        return Timing.TotalTime - lastProgress < stallSeconds;
    }

    internal void RequireWater(WayPoint destination, Portal span) =>
        (swimPassages ??= [])[destination] = span;

    internal bool IsNearDoor(Character actor, Door door, Vector2 waypoint)
    {
        var size = door.Item.Rect.Size;
        Vector2 diff = door.Item.WorldPosition - actor.WorldPosition;
        // A descending climber can rest on the lid with the feet below the
        // collider. Measure the lower extent from the controller's floor height.
        return door.LinkedGap.IsHorizontal
            ? Math.Abs(diff.X) <= (size.X + shape.Right - shape.Left) / 2f + 16 &&
                Math.Abs(waypoint.Y - actor.WorldPosition.Y) <= (shape.Top - shape.Bottom) / 2f + 16
            : Math.Abs(diff.Y) <= size.Y / 2f + 16 +
                Math.Max((shape.Top - shape.Bottom) / 2f, diff.Y < 0 ? shape.StandingOffset : 0) &&
                Math.Abs(waypoint.X - actor.WorldPosition.X) <= (shape.Right - shape.Left) / 2f + 16;
    }
    internal RouteStep[] Steps { get; private set; } = [];
    private Dictionary<WayPoint,(Gap Crossing,List<Gap> Doors,RouteStep Original)>? stacks;

    // Keep the original crossing position and hull. Vanilla steering sees
    // one real door at a time, including its own controllers and cooldown.
    private bool UpdateStack(int index, Gap crossing, List<Gap> doors, RouteStep original)
    {
        var node = Steps[index].Target;
        Gap? pending = null;
        foreach (var gap in doors)
        {
            if (gap.Removed || gap.IsDisabled || gap.ConnectedDoor is not { Impassable: false } door) { return false; }
            if (door.IsBroken || door.IsFullyOpen) { continue; }
            if (!door.CanBeTraversed && shape.Actor is { } actor &&
                !NavigationWorld.Instance.DoorAllowed(door,actor)) { return false; }
            if (door.IsOpen) { pending = gap; }
            else
            {
                if (NavigationWorld.ConflictingToggle(gap,doors)) { return false; }
                pending ??= gap;
            }
        }
        var span = pending == null ? NavigationWorld.LiveOpening(crossing) : NavigationWorld.PlannedOpening(crossing,shape);
        if (!NavigationWorld.StackFits(crossing,node.WorldPosition,shape,span)) { return false; }
        node.ConnectedGap = pending ?? crossing;
        Steps[index] = pending == null ? original :
            original with { Action = NavAction.Door, Interaction = pending.ConnectedDoor.Item };
        return true;
    }

    internal bool WaitingForStack(WayPoint? node) => stacks != null &&
        node?.ConnectedDoor is { IsOpen: true, IsFullyOpen: false, IsBroken: false } && stacks.ContainsKey(node);

    internal WayPoint? ActivePlatformDrop;
    internal void SetActions(SteeringPath path, IndoorsSteeringManager? owner, QueryPolicy policy)
    {
        var actor = owner?.character;
        Steps = new RouteStep[path.Nodes.Count];
        for (int i = 0; i < Steps.Length; i++)
        {
            var n = path.Nodes[i];
            var previous = i > 0 ? path.Nodes[i - 1] : null;
            if (shape.Walk && !n.IsInWater && n.CurrentHull is Hull hull &&
                RegionFor(RegionKey.Room(hull)) is Region room && room.ItemFloors != null)
            {
                var end = room.ToLocal(n.WorldPosition);
                var start = previous == null ? end : room.ToLocal(previous.WorldPosition);
                foreach (var face in room.ItemFloors)
                {
                    if (face.Clip(start,end,out float lo,out float hi) && hi > lo && face.Supported(actor))
                    { (footing ??= []).Add((i,face)); }
                }
            }
            bool crouch = shape.Crouches && !n.IsInWater && !CanStand(previous,n);
            var stairExit = previous?.Stairs is Structure previousStair && n.Stairs != previousStair && n.ConnectedDoor == null &&
                n.Ladders == null && !n.IsInWater ? previousStair : null;
            var drop = platformDrops?.GetValueOrDefault(n);
            var platform = drop?.Surface;
            RouteStep step = n switch
            {
                _ when platform != null => new(n, NavAction.Drop, platform),
                { ConnectedDoor: Door d } => new(n, owner?.ShouldBreakDoor(d) == true && !d.IsOpen ? NavAction.BreakDoor : NavAction.Door, d.Item),
                { ConnectedGap: Gap g } => new(n, g.ConnectedWall != null || g.ShouldBeSaved ? NavAction.Breach : NavAction.Dock, g),
                { Ladders: Ladder l } when actor == null || actor.CanClimb && policy.CanUseLadder(l,actor) => new(n, NavAction.Climb, l.Item),
                _ when stairExit != null && n.WorldPosition.Y <= previous!.WorldPosition.Y => new(n, NavAction.Drop, stairExit),
                { Stairs: Structure stairs } => new(n, NavAction.Stairs, stairs),
                _ when shape.Vessel != null => new(n, NavAction.Steer, null),
                _ when n.IsInWater => new(n, NavAction.Swim, null),
                _ when previous != null && shape.Walk && !crouch && actor?.AnimController is HumanoidAnimController &&
                    IsDirectAscent(previous, n) => new(n, NavAction.Ascend, null),
                _ when previous != null && previous.WorldPosition.Y - n.WorldPosition.Y > 48 => new(n, NavAction.Drop, null),
                _ when crouch => new(n, NavAction.Crouch, null),
                _ => new(n, NavAction.Walk, null)
            };
            var direction = step.Action switch
            {
                NavAction.Ascend => VerticalDirection.Ascend,
                NavAction.Drop when platform == null && previous != null && IsWalkingDescent(previous,n) => VerticalDirection.Drop,
                NavAction.Drop => VerticalDirection.Drop | VerticalDirection.OneWay,
                NavAction.Climb or NavAction.Stairs => VerticalDirection.Both,
                _ => VerticalDirection.None
            };
            Steps[i] = step with
            {
                RequiresCrouch = crouch,
                DropSurface = platform ?? stairExit,
                ForcedDrop = drop is { Forced: true },
                OntoPlatform = drop is { OntoPlatform: true },
                Direction = direction
            };
            if (n.ConnectedGap is Gap crossing && NavigationWorld.StackDoors(crossing,n.WorldPosition,shape) is { } doors)
            {
                (stacks ??= [])[n] = (crossing,doors,Steps[i]);
                if (!UpdateStack(i,crossing,doors,Steps[i])) { path.Unreachable = true; }
            }
            // A raised sill can end directly at a stack crossing. Once clear,
            // use the same horizontal step as on the adjoining floor.
            if (i >= 2 && Steps[i-1].WalksOnFloor && (Steps[i].WalksOnFloor ||
                !n.IsInWater && n.ConnectedGap is { IsHorizontal: true, IsRoomToRoom: true } opening &&
                NavigationWorld.LiveOpening(opening).Height > opening.Rect.Height) &&
                previous!.CurrentHull is Hull deck && n.CurrentHull == deck && Steps[i-2].Target.CurrentHull == deck &&
                RegionFor(RegionKey.Room(deck))?.OnFloorStep(previous.WorldPosition) == true)
            {
                // A refresh at the lip can put the first corner behind the
                // actor. Follow the outgoing edge across the step in that case.
                int sign = Math.Sign(n.Position.X-previous.Position.X);
                if (i == 2 || sign * (previous.Position.X-Steps[i-2].Target.Position.X) >= 0)
                { Steps[i-1] = Steps[i-1] with { StepDirection = sign }; }
            }
        }
    }
    // A short approach typically stays in one room with no gates.
    // Keep its region directly and only index multi-region routes.
    private readonly Dictionary<RegionKey, Region>? byKey = regions.Length > 1 ? regions.ToDictionary(r => r.Key) : null;
    private Region? RegionFor(RegionKey key) => regions.Length == 1
        ? (regions[0].Key == key ? regions[0] : null) : byKey?.GetValueOrDefault(key);

    internal bool NeedsCrouch(SteeringPath path)
    {
        if (!shape.Crouches || Steps.Length == 0) { return false; }
        int i = Math.Clamp(path.CurrentIndex,0,Steps.Length - 1);
        if (Steps[i].RequiresCrouch) { return true; }
        // Switch posture before the leading edge reaches a low opening.
        if (i+1 >= Steps.Length || !Steps[i+1].RequiresCrouch || shape.Actor == null) { return false; }
        float lead = Math.Max(shape.Right-shape.Left,shape.Crouch.HalfWidth*2);
        return Vector2.DistanceSquared(shape.Actor.WorldPosition,Steps[i].Target.WorldPosition) <= lead*lead;
    }

    private bool CanStand(WayPoint? from, WayPoint to)
    {
        if (to.CurrentHull == null) { return false; }
        var standing = shape with { Crouches = false };
        var world = NavigationWorld.Instance;
        var destination = world.Geometry(RegionKey.Room(to.CurrentHull),standing);
        Vector2 Raised(WayPoint point) => point.Ladders != null || point.IsInWater ? point.WorldPosition :
            point.WorldPosition + Vector2.UnitY * (standing.WalkOffset - shape.WalkOffset);
        if (from == null) { return HasStandingPoint(destination,to); }
        if (from.CurrentHull == to.CurrentHull)
        {
            var a = Raised(from);
            var b = Raised(to);
            return !destination.Blocked(a,b,standing) &&
                destination.CoversWalkingSegment(a,b,useLadder: from.Ladders != null && from.Ladders == to.Ladders,actor:shape.Actor);
        }
        return from.CurrentHull != null && (from.ConnectedGap ?? to.ConnectedGap) is Gap passage &&
            NavigationWorld.Usable(passage,0,standing) &&
            HasStandingPoint(world.Geometry(RegionKey.Room(from.CurrentHull),standing),from) && HasStandingPoint(destination,to);

        bool HasStandingPoint(Region region, WayPoint point)
        {
            var at = Raised(point);
            return !region.Blocked(at,at,standing) && region.Project(at,1,
                (face,_) => face.Mode == NavAction.Walk && face.Supported(shape.Actor) || point.Ladders != null && face.Mode == NavAction.Climb).Face != null;
        }
    }

    private bool IsDirectAscent(WayPoint from, WayPoint to) =>
        from.CurrentHull != null && from.CurrentHull == to.CurrentHull &&
        RegionFor(RegionKey.Room(from.CurrentHull)) is Region region &&
        Region.IsDirectAscent(new(region, from.WorldPosition, from.ConnectedGap), new(region, to.WorldPosition, to.ConnectedGap),shape.Actor);

    // The funnel can collapse a whole flight of platform steps into a single
    // descending edge. Only treat it as reversible when supported throughout.
    private bool IsWalkingDescent(WayPoint from, WayPoint to)
    {
        if (!shape.Walk || from.CurrentHull == null || from.CurrentHull != to.CurrentHull ||
            from.ConnectedGap != null || from.Ladders != null || from.Stairs != null || from.IsInWater ||
            RegionFor(RegionKey.Room(from.CurrentHull)) is not Region region ||
            region.Platforms is not { Count: > 1 }) { return false; }
        return region.CoversWalkingSegment(from.WorldPosition,to.WorldPosition,actor:shape.Actor);
    }

    private Dictionary<Gap, (int State, Vector2 Location)>? gates = gaps.Length == 0
        ? null : gaps.ToDictionary(g => g, g => (DoorState(g), g.Position));
    private Hull? dockingOrigin;
    internal void AddDockingExit(Hull origin, NavigationWorld.DockingExit exit, bool blocked)
    {
        dockingOrigin = origin;
        gates ??= new();
        if (exit.Middle is Gap middle) { gates.TryAdd(middle, (DoorState(middle), middle.Position)); }
        if (!blocked) { gates.TryAdd(exit.Hatch, (DoorState(exit.Hatch), exit.Hatch.Position)); }
    }
    private int cursor;
    private int lastHelmIndex = -1;
    private float lastHelmDistance;
    internal bool HelmIsAdvancing(SteeringPath path, Submarine sub)
    {
        if (path.CurrentNode is not WayPoint current) { return false; }
        float distance = Vector2.Distance(sub.WorldPosition,current.WorldPosition);
        bool moved = lastHelmIndex != path.CurrentIndex || lastHelmDistance - distance > 100;
        lastHelmIndex = path.CurrentIndex;
        lastHelmDistance = distance;
        return moved && NavigationWorld.Instance.SegmentFits(sub.WorldPosition,current.WorldPosition,shape);
    }
    internal static int DoorState(Gap g) => HashCode.Combine(g.ConnectedDoor?.IsStuck, g.ConnectedDoor?.IsJammed,
        g.ConnectedDoor?.Impassable, g.ConnectedDoor?.IsBroken, g.linkedTo.Count, g.ConnectedDoor == null && g.Open <= 0.05f,
        g.IsHorizontal && g.IsRoomToRoom ? NavigationWorld.LiveOpening(g) : default);
    private bool Current(Region r) => !r.Obsolete && r.Key.Hull?.Removed != true && r.Key.Surface?.Active != false &&
        ReferenceEquals(r, NavigationWorld.Instance.Geometry(r.Key, shape));
    private List<(int Until,Face Face)>? footing;
    private long checkedBreaches = -1;
    internal bool BrokenFooting(SteeringPath path)
    {
        var world = NavigationWorld.Instance;
        if (checkedBreaches == world.BreachRevision) { return false; }
        if (world.CrossesBrokenLip(path, shape)) { return true; }
        checkedBreaches = world.BreachRevision;
        return false;
    }

    internal bool Valid(SteeringPath path)
    {
        using var timing = new SimulationTime.Section();
        if (TurnGap != null && (TurnGap.Removed || !PetNavigation.SafeDrop(TurnGap,shape.Actor!))) { return false; }
        if (BrokenFooting(path)) { return false; }
        if (footing != null)
        {
            foreach (var (until,face) in footing)
            {
                if (until >= path.CurrentIndex && !face.Supported(shape.Actor)) { return false; }
            }
        }
        if (dockingOrigin is { } origin && !NavigationWorld.Instance.IsDockingPassage(origin)) { return false; }
        if (blockedDoor?.Item.Removed == true || blockedDoor?.CanBeTraversed == true) { return false; }
        if (BlockedWall is { } wall && !wall.Intact) { return false; }
        if (BlockedExterior is { } ice && !ice.Intact) { return false; }
        if (shape.StandingOffset > 0 && shape.Actor is { AnimController.CanWalk: true } actor)
        {
            if (shape.StableGait && actor.AIController is EnemyAIController ai)
            {
                var live = AgentShape.ForCharacter(ai,ai.MinGapSize,planGaits:true);
                if (!live.StableGait || live.StandingOffset != shape.StandingOffset ||
                    live.GroundedHalfSize.X > shape.GroundedHalfSize.X ||
                    live.GroundedHalfSize.Y > shape.GroundedHalfSize.Y) { return false; }
            }
            else if (AgentShape.StandingHeight(actor.AnimController) != shape.StandingOffset) { return false; }
        }
        // A fall or a change of control can put the walker on another deck.
        // A detour back to the old node doesn't make that node a direct step.
        // Discard before a reachability flood consumes the next seek's budget.
        if (shape.StandingOffset > 0 && shape.Actor is { AIController: HumanAIController, IsClimbing: false,
                CurrentHull: Hull landed, AnimController: { InWater: false, Stairs: null } } walker &&
            path.CurrentNode is { CurrentHull: Hull intended } next && intended != landed &&
            next.Submarine == walker.Submarine && Math.Abs(next.WorldPosition.Y - walker.WorldPosition.Y) > shape.StandingOffset &&
            !NavigationWorld.Instance.IsDockingPassage(landed) &&
            RegionFor(RegionKey.Room(NavigationWorld.Instance.RoomAt(landed,walker.WorldPosition))) == null) { return false; }
        if (shape.Vessel is Submarine sub)
        {
            var current = AgentShape.ForVessel(sub);
            if (current.Left != shape.Left || current.Right != shape.Right ||
                current.Top != shape.Top || current.Bottom != shape.Bottom) { return false; }
        }
        if (path.CurrentNode is WayPoint at && at.CurrentHull == null &&
            !(BlockedExterior is { } contact && shape.Actor is { } swimmer && contact.HasLine(swimmer) &&
                ApproachTool?.HasReach(swimmer,this) == true))
        {
            var pos = shape.Actor?.WorldPosition ?? shape.Vessel?.WorldPosition;
            if (pos.HasValue && ExteriorObstacles.SegmentBlocked(PathViews.RegionOf(at),pos.Value,at.WorldPosition,shape)) { return false; }
        }
        for (int i = path.CurrentIndex; i < Math.Min(path.CurrentIndex + 2, path.Nodes.Count); i++)
        {
            var n = path.Nodes[i];
            if (platformDrops?.GetValueOrDefault(n).Surface is { } platform)
            {
                if (platform.Removed || platform.IsDisabled) { return false; }
                // A forced drop can miss a one-way landing even inside the
                // same hull. Replan from the lower floor once the fall stops.
                if (i == path.CurrentIndex && !n.IsInWater &&
                    shape.Actor is { IsClimbing: false, AnimController: HumanoidAnimController
                        { OnGround: true, InWater: false } anim } landedActor &&
                    n.WorldPosition.Y - landedActor.WorldPosition.Y > 2 * Region.WalkBandHalfHeight &&
                    Math.Abs(anim.Collider.LinearVelocity.Y) < PlatformDrop.ReleaseSpeed(anim))
                { return false; }
            }
            if (stacks != null && stacks.TryGetValue(n,out var stack))
            {
                var previousDoor = n.ConnectedDoor;
                if (!NavigationWorld.Usable(stack.Crossing,0,shape) ||
                    !UpdateStack(i,stack.Crossing,stack.Doors,stack.Original)) { return false; }
                // Native steering suspends door checks while stationary. Wake
                // it for the next independent control without resetting its
                // button cooldown or interacting from a path query.
                if (n.ConnectedDoor is { IsClosed: true } nextDoor && nextDoor != previousDoor &&
                    shape.Actor?.AIController is HumanAIController ai && ai.PathSteering.CurrentPath == path)
                { ai.PathSteering.checkDoorsTimer = 0; }
            }
            else if (n.ConnectedGap is Gap g && gates != null && gates.TryGetValue(g,out var gate) &&
                (shape.PetDrop && !g.IsHorizontal && !PetNavigation.SafeDrop(g,shape.Actor!) ||
                !NavigationWorld.Usable(g,0,shape) || DoorState(g) != gate.State ||
                !g.IsRoomToRoom && Vector2.DistanceSquared(g.Position,gate.Location) > 32*32)) { return false; }
            if (i > 0 && n.ConnectedGap is { ConnectedWall.Submarine: Submarine wallFrame } opening &&
                path.Nodes[i - 1] is WayPoint approach && approach.ConnectedGap == opening &&
                !ExteriorObstacles.BreachClear(wallFrame,approach.WorldPosition,n.WorldPosition,shape)) { return false; }
            var key = PathViews.RegionOf(n);
            if (RegionFor(key) is Region r)
            {
                if (!Current(r)) { return false; }
                if (swimPassages != null && swimPassages.TryGetValue(n,out var span) &&
                    !NavigationWorld.CanSwimAcross(r,span,shape)) { return false; }
                // While the actor is still on its verified corridor the live
                // checks above suffice. Recheck from a displaced actor, never
                // from the level origin or an unrelated docking port.
                if (i == path.CurrentIndex && r.Project(n.WorldPosition, 2).Face is Face current)
                {
                    if (!current.Allows(shape)) { return false; }
                    bool displaced = shape.Actor?.CurrentHull is Hull actual &&
                        RegionFor(RegionKey.Room(NavigationWorld.Instance.RoomAt(actual,shape.Actor.WorldPosition))) == null &&
                        !NavigationWorld.Instance.IsDockingPassage(actual);
                    if ((shape.Actor == null || displaced) && !NavigationWorld.Instance.Reachable(current,shape))
                    { return false; }
                }
            }
        }
        cursor = (cursor + 1) % regions.Length;
        return Current(regions[cursor]);

    }
}
