using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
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
        if (shape.StandingOffset > 0 && shape.Actor is { AnimController.CanWalk: true } actor &&
            AgentShape.StandingHeight(actor.AnimController) != shape.StandingOffset) { return false; }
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
                (!NavigationWorld.Usable(g,0,shape) || DoorState(g) != gate.State ||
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

internal static partial class Navigator
{
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<SteeringPath,SearchBudget> interrupted = new();
    private static SteeringPath BudgetFailure(SearchBudget budget)
    {
        var failure = NoPath(budget.Failure);
        interrupted.Add(failure,budget);
        return failure;
    }
    internal static bool BudgetExceeded(SteeringPath path) => interrupted.TryGetValue(path, out _);

    // Reserve most of the budget for finding a feasible path and for
    // alternatives around hazards, rather than polishing a safe route.
    private const int RefinementFaceLimit = 128;
    internal static readonly ConditionalWeakTable<SteeringPath, RouteRecord> Routes = new();
    internal static readonly ConditionalWeakTable<SteeringPath, string> Failures = new();
    private sealed class RequestHistory { internal Vector2? Goal; internal string? Invalidation; }
    private static readonly ConditionalWeakTable<PathFinder, RequestHistory> history = new();
    internal static void Invalidated(PathFinder finder) => history.GetOrCreateValue(finder).Invalidation = "Passage or geometry changed";
    internal static long Queries;
    private static readonly TimingSamples durations = new();
    internal static double P95 => durations.P95;
    internal static void PrepareSearch()
    {
        RuntimeHelpers.RunClassConstructor(typeof(QueryPolicy).TypeHandle);
        using var buffers = SearchBuffers.Rent();
        buffers.Open.EnsureCapacity(128);
        buffers.Alternatives.EnsureCapacity(64);
        buffers.Labels.EnsureCapacity(512);
        buffers.Best.EnsureCapacity(512);
        buffers.Bounds.EnsureCapacity(512);
        buffers.Visits.EnsureCapacity(512);
        buffers.Ranges.EnsureCapacity(128);
        buffers.Exits.EnsureCapacity(512);
        buffers.Clipped.EnsureCapacity(16);
        buffers.Parts.EnsureCapacity(8);
        buffers.Lines.EnsureCapacity(32);
    }

    // Exercise the closed collection types without renting or publishing a
    // buffer. Mesh preparation can be using the shared idle slot concurrently.
    internal static void PrepareSearchCollections()
    {
        var buffers = new SearchBuffers();
        for (int i = 0; i < 8; i++)
        {
            var region = new Region(new(null,i,0), default, empty:true);
            var face = new Face(region, Vector2.Zero, Vector2.UnitX, Vector2.UnitY, NavTag.Walk);
            buffers.Open.Enqueue(i, new(-i));
            buffers.Visits.Add(default);
            buffers.Bounds.Add(default);
            buffers.Exits.Add(default);
            buffers.Labels.Add((face, face.Center, null), i);
            buffers.Ranges.Add(face, default);
            buffers.Lines.Add(region, (i, 1));
            buffers.Preferred.Add(region, (face.Center, i, i));
            buffers.TowardGoal.Add(region, (region, face.Center, i));
            buffers.Labels.TryGetValue((face, face.Center, null), out _);
            buffers.Ranges.TryGetValue(face, out _);
            buffers.Lines.TryGetValue(region, out _);
            buffers.Preferred.TryGetValue(region, out _);
            buffers.TowardGoal.TryGetValue(region, out _);
        }
        while (buffers.Open.TryDequeue(out _, out _)) { }
    }

    internal static void Reset() { Routes.Clear(); Failures.Clear(); suspended.Clear(); history.Clear(); Queries = 0; durations.Clear(); }

    internal static SteeringPath Find(PathFinder finder, Vector2 start, Vector2 end, Submarine? host, float gapWidth,
        Func<PathNode, bool>? startFilter, Func<PathNode, bool>? endFilter, Func<PathNode, bool>? nodeFilter,
        float outsidePenalty, Hull? startHull, bool visibility, string reason, AgentShape? overrideShape = null,
        Structure? currentStairs = null, SteeringPath? currentPath = null, bool localSwimProbe = false,
        bool allowSegments = false)
    {
        using var timing = new SimulationTime.Section();
        long time = Stopwatch.GetTimestamp();
        bool meshReady = NavigationWorld.Instance.Frozen;
        var offset = host?.Position ?? Vector2.Zero;
        var a = ConvertUnits.ToDisplayUnits(start) + offset;
        var b = ConvertUnits.ToDisplayUnits(end) + offset;
        var shape = overrideShape ?? Shape(finder, gapWidth, host ?? startHull?.Submarine, a, b);
        var budget = new SearchBudget(shape.Character,localSwimProbe);
        var previous = history.GetOrCreateValue(finder);
        string cause = previous.Invalidation ?? (previous.Goal is not Vector2 old ? "New route" :
            Vector2.DistanceSquared(old, b) > 16 ? "Target moved" : "Route refresh");
        previous.Goal = b; previous.Invalidation = null;
        string description = $"{cause} ({reason})";
        SteeringRequest? request = allowSegments && shape.Actor != null && !localSwimProbe
            ? new(finder, shape, host, end, gapWidth, outsidePenalty, visibility, startFilter, endFilter,
                nodeFilter, finder.GetNodePenalty, finder.GetSingleNodePenalty, finder.ApplyPenaltyToOutsideNodes,
                CrewDestination.For(shape,b)?.Target)
            : null;
        bool resumedWall = false;
        SteeringPath path;
        QueryPolicy policy;
        // Try standing and crouching without platform drops before admitting
        // ordinary drops, then forced ones. All passes share the same budget.
        bool RetryWithDrops(SteeringPath result)
        {
            if (budget.DeferredDrops == DropAllowance.None || budget.Exhausted) { return false; }
            if (!result.Unreachable && !(allowSegments && NavigationSettings.ClearObstacles &&
                Routes.TryGetValue(result,out var approach) && approach.BlockedDoor != null)) { return false; }
            budget.AllowedDrops = budget.DeferredDrops;
            budget.DeferredDrops = DropAllowance.None;
            string label = budget.AllowedDrops == DropAllowance.Forced ? "Forced drop" : "Platform drop";
            description = $"[{label}] {cause} ({reason})";
            return true;
        }
        do
        {
            policy = new QueryPolicy(finder, host, Math.Max(gapWidth, shape.Character ? shape.Right - shape.Left : 0),
                outsidePenalty, startFilter, endFilter, nodeFilter, budget:budget);
            if (shape.Vessel != null && host == null && Level.Loaded is Level level &&
                finder.GetNodePenalty?.Target is Steering { navigateTactically: false } helm &&
                end == ConvertUnits.ToSimUnits(helm.LevelEndSelected ? level.EndExitPosition : level.StartExitPosition))
            {
                var exit = helm.LevelEndSelected ? level.EndExitPosition : level.StartExitPosition;
                path = SearchHelmExit(a, exit, level, shape, policy, visibility, description);
            }
            else if (NavigationSettings.Crew && endFilter != null && shape.Actor?.AIController is HumanAIController human &&
                human.ObjectiveManager.GetActiveObjective() is AIObjectiveGoTo { Target: Gap leak } approach &&
                leak.ConnectedWall != null && Vector2.DistanceSquared(leak.WorldPosition, b) < 4)
            {
                // A standing search can exhaust the entire budget looking for a way
                // around a low repair point. Share the remaining faces with the retry.
                // A refresh while swimming indoors can still need a crouched walk
                // after leaving the water. Submerged edges retain full swim clearance.
                var crouching = !shape.Actor.AnimController.InWater || shape.Actor.CurrentHull != null
                    ? shape.Crouching() : null;
                budget.ReserveForCrouch = crouching.HasValue;
                path = SearchLeak(leak, approach.CloseEnough, a, b, shape, startHull, policy, visibility,
                    description, currentStairs, currentPath);
                budget.ReserveForCrouch = false;
                if (path.Unreachable && !budget.Exhausted && crouching is AgentShape low)
                {
                    var lowPolicy = new QueryPolicy(finder, host, Math.Max(gapWidth, low.Right - low.Left),
                        outsidePenalty, startFilter, endFilter, nodeFilter, crouching:true, budget:budget);
                    var lowPath = SearchLeak(leak, approach.CloseEnough, a, b, low, startHull, lowPolicy, visibility,
                        $"[Crouch] {description}", currentStairs, currentPath);
                    if (!lowPath.Unreachable) { path = lowPath; policy = lowPolicy; }
                }
            }
            else
            {
                policy.AllowSegments = allowSegments && shape.Actor?.AIController is HumanAIController;
                if (request is { } steering && currentPath != null &&
                    suspended.TryGetValue(currentPath,out var prior) && prior.Wall != null &&
                    TakeSearch(currentPath,steering,a,policy) is { Wall: { } wall } savedWall)
                {
                    resumedWall = true;
                    path = wall.Search(a,b,shape,policy,description,steering,savedWall)
                        ?? NoPath("Cannot reach the current obstacle");
                    break;
                }
                // A retry may be the search that ran out of faces. Replaying
                // standing first could spend every subsequent slice on it.
                if (request is { } active && currentPath != null &&
                    suspended.TryGetValue(currentPath,out var pendingSearch) && pendingSearch.Crouching &&
                    shape.Crouching() is AgentShape low && shape.Actor?.AnimController.InWater == false)
                {
                    var lowPolicy = new QueryPolicy(finder,host,Math.Max(gapWidth,low.Right - low.Left),
                        outsidePenalty,startFilter,endFilter,nodeFilter,crouching:true,budget:budget);
                    var lowRequest = active with { Shape = low };
                    if (TakeSearch(currentPath,lowRequest,a,lowPolicy) is { } saved)
                    {
                        var home = shape.Actor.CurrentHull?.Submarine ?? shape.Actor.Submarine;
                        string label = $"[Crouch] {description}";
                        path = SearchCorridor(a,b,low,lowPolicy,label,home,
                            saved.Source,saved.Target,saved.ApproachDoors,request:lowRequest,resume:saved);
                        if (path.Unreachable && !saved.ApproachDoors && lowPolicy.CanApproachBlockedDoors)
                        {
                            // Standing deferred its door pass until crouching had
                            // been ruled out. Reproject from the actor's live side.
                            if (saved.RetryStandingDoors)
                            {
                                var from = Endpoint(a,shape,startHull,policy,true,visibility,currentStairs,currentPath,home);
                                var to = Endpoint(b,shape,null,policy,false,visibility,preferred:home,requireReachability:false);
                                if (from.Face != null && to.Face != null)
                                {
                                    var retryDoor = new DoorRetry(home,(from.Face,from.Point),(to.Face,to.Point));
                                    path = retryDoor.TryApproach(a,b,shape,policy,description,path,active);
                                    if (!path.Unreachable) { continue; }
                                }
                            }
                            var retryLow = new DoorRetry(home,saved.Source,saved.Target);
                            path = retryLow.TryApproach(a,b,low,lowPolicy,label,path,lowRequest);
                        }
                        if (!path.Unreachable) { policy = lowPolicy; }
                        continue;
                    }
                }
                path = Search(a, b, shape, startHull, policy, visibility, description, currentStairs, currentPath,
                    overrideShape?.Actor?.AIController is EnemyAIController && !policy.HasCallbacks, out var retry,
                    deferDoors: nodeFilter == null && shape.CanCrouch && shape.Actor is { AnimController.InWater: false },
                    request:request);
                // The isolated branch already tried the current obstruction
                // with validated endpoints. Do not retry with another posture.
                if (policy.IsolatedDestination) { break; }
                Routes.TryGetValue(path, out var standing);
                bool fallback = path.Unreachable || standing?.BlockedDoor != null;
                // Linked hulls can be subdivisions of one room separated by a low beam.
                // Compare postures only if the standing route leaves that pair.
                bool detour = standing is { HasContinuation: false, RegionCount: > 2 } &&
                    policy.EstimatesTravelTime && shape.Actor?.AIController is HumanAIController;
                if (!budget.Exhausted && (fallback || detour) &&
                    shape.Actor is { AnimController.InWater: false } && shape.Crouching() is AgentShape crouched &&
                    Hull.FindHull(a, startHull) is { Submarine: Submarine vessel } origin &&
                    Hull.FindHull(b) is { } destination && destination.Submarine == vessel &&
                    (fallback || origin.linkedTo.Contains(destination)))
                {
                    var crouchPolicy = new QueryPolicy(finder, host, Math.Max(gapWidth, crouched.Right - crouched.Left),
                        outsidePenalty, startFilter, endFilter, nodeFilter, crouching:true, budget:budget);
                    string lowReason = $"[Crouch] {description}";
                    SteeringRequest? lowRequest = path.Unreachable && request is { } live
                        ? live with { Shape = crouched } : null;
                    var crouchPath = Search(a, b, crouched, startHull, crouchPolicy, visibility, lowReason,
                        currentStairs, currentPath, false, out var lowRetry, deferDoors: nodeFilter == null,
                        request:lowRequest);
                    // A complete crouching path always wins over stopping at a door.
                    // If both postures failed, still prefer the standing approach.
                    if (Routes.TryGetValue(crouchPath,out var route) && route.BlockedDoor == null &&
                        (!route.HasContinuation || path.Unreachable) && (fallback || route.TravelCost < standing!.TravelCost) &&
                        !route.BrokenFooting(crouchPath))
                    {
                        if (retry.HasValue && suspended.TryGetValue(crouchPath,out var pendingLow))
                        { pendingLow.RetryStandingDoors = true; }
                        path = crouchPath;
                        policy = crouchPolicy;
                    }
                    else if (fallback)
                    {
                        if (retry is { } standingRetry)
                        { path = standingRetry.TryApproach(a,b,shape,policy,description,path,request); }
                        if (path.Unreachable)
                        {
                            if (lowRetry is { } crouchingRetry)
                            { crouchPath = crouchingRetry.TryApproach(a,b,crouched,crouchPolicy,lowReason,crouchPath,lowRequest); }
                            if (!crouchPath.Unreachable) { path = crouchPath; policy = crouchPolicy; }
                        }
                    }
                }
                else if (retry is { } pending) { path = pending.TryApproach(a,b,shape,policy,description,path,request); }
            }
        } while (RetryWithDrops(path));
        // Only the live steering request may substitute an approach for a
        // failed route. A feasibility query must not promise a future breach.
        if (path.Unreachable && !resumedWall && !policy.IsolatedDestination && request.HasValue && CanClearObstacle(shape,policy))
        {
            // The exterior probe checks its own destination and crossing directly.
            if (shape.Actor!.Submarine == null && Hull.FindHull(b) == null)
            { path = ApproachExterior(a,b,shape,policy,description) ?? path; }
            else if (!policy.MissingDestination && !budget.Exhausted)
            { path = ApproachWall(a,b,shape,policy,visibility,description,request.Value) ?? path; }
        }
        if (path.Unreachable && budget.Exhausted)
        {
            path = BudgetFailure(budget);
        }
        if (Routes.TryGetValue(path, out var record))
        {
            if (record.BrokenFooting(path)) { path = NoPath("Broken uphill footing without clearance to drop"); }
            else
            {
                record.SetActions(path, finder.GetNodePenalty?.Target as IndoorsSteeringManager, policy);
                EnvironmentReview.Register(path,policy.Environment);
            }
        }
        Queries++;
        double elapsed = Stopwatch.GetElapsedTime(time).TotalMilliseconds;
        durations.Add(elapsed);
        NavigationMetrics.RecordQuery(meshReady, shape.Actor?.AIController is HumanAIController, elapsed);
        return path;
    }

    private static SteeringPath SearchLeak(Gap leak, float reach, Vector2 a, Vector2 b, AgentShape shape,
        Hull? startHull, QueryPolicy policy, bool visibility, string description, Structure? currentStairs,
        SteeringPath? currentPath)
    {
        // A breach is centered in the wall. Its position can be outside every Hull.
        // Approach it from a linked room without requiring a passage through the breach.
        SteeringPath? repairPath = null, doorApproach = null;
        float bestScore = float.PositiveInfinity;
        bool needsTrigger = false;
        var actor = shape.Actor!;
        var aimOffset = actor.AnimController.AimSourceWorldPos - actor.WorldPosition;
        Vector2 workPosition = b - aimOffset;
        // AIObjectiveFixLeak accepts directly linked subdivisions of the same room.
        // A narrow strip beneath a window can exhaust the search budget
        // before we try the adjoining deck. Check the larger subdivision
        // first if the tool can span the strip. Linked rooms still require
        // a verified welding position, never a generic endpoint projection.
        var sides = leak.linkedTo.OfType<Hull>();
        var linked = sides.SelectMany(h => h.linkedTo.OfType<Hull>());
        bool narrow = leak.linkedTo is [Hull side] && side != actor.CurrentHull && side.Rect.Width < reach;
        var rooms = narrow ? linked.Where(h => h.Rect.Width >= reach).Union(sides).Union(linked)
            : sides.OrderByDescending(h => h == actor.CurrentHull).Union(linked);
        foreach (Hull room in rooms)
        {
            if (policy.Budget.Exhausted || narrow && repairPath != null) { break; }
            bool adjacent = leak.linkedTo.Contains(room);
            if (!adjacent && repairPath != null) { break; }
            if (room.Submarine != leak.Submarine || room.Removed) { continue; }
            var station = WeldingPosition.Select(leak, room, shape, aimOffset, reach, policy, visibility);
            if (!adjacent && station == null) { continue; }
            if (!needsTrigger && station is { } spot &&
                policy.MinimumTravelCost(a, spot.Point) + spot.Penalty >= bestScore) { continue; }
            SteeringPath SearchRoom(Vector2 target, float radius, WeldingPosition? welding = null) =>
                Search(a,target,shape,startHull,policy,visibility,description,currentStairs,currentPath,
                    false,out _,room,radius,welding:welding);

            var candidate = SearchRoom(station?.Point ?? workPosition,reach,station);
            if (adjacent && station != null && candidate.Unreachable)
            {
                station = null;
                candidate = SearchRoom(workPosition,reach);
            }
            if (adjacent && candidate.Unreachable && room.WaterVolume > 0)
            {
                // A swimmer can turn. Try the full tool radius, then inset toward the room
                // so a projection beyond a corner still stays within reach.
                candidate = SearchRoom(b,reach);
                if (candidate.Unreachable)
                {
                    var inward = room.WorldPosition - b;
                    float inset = Math.Min(inward.Length(),reach * 0.6f);
                    if (inset > 0)
                    { candidate = SearchRoom(b + Vector2.Normalize(inward) * inset,reach - inset); }
                }
                if (candidate.Unreachable && NavigationWorld.Instance.Frozen)
                {
                    // A dry anchor below a ceiling leak still needs a valid final swim.
                    var anchor = SearchRoom(b,float.PositiveInfinity);
                    if (TryFinishSwim(anchor,room,b,reach,Vector2.Distance(b,workPosition),policy,visibility))
                    { candidate = anchor; }
                    else if (!policy.Budget.Exhausted && WeldingPosition.DeckBelow(leak,room,shape,policy) is { } deck)
                    {
                        anchor = SearchRoom(deck.Point,float.PositiveInfinity,deck);
                        if (TryFinishSwim(anchor,room,b,reach,aimOffset.Length(),policy,visibility))
                        { candidate = anchor; }
                    }
                }
            }
            if (candidate.Unreachable) { continue; }
            if (Routes.TryGetValue(candidate,out var route) && route.BlockedDoor != null)
            {
                if (doorApproach == null || candidate.Cost < doorApproach.Cost) { doorApproach = candidate; }
                continue;
            }
            float score = candidate.Cost + (station?.Penalty ?? 2f);
            bool trigger = leak.linkedTo.Count > 1 && WeldingPosition.NeedsHatchTrigger(candidate, a);
            if (repairPath != null && (trigger == needsTrigger ? score >= bestScore : trigger)) { continue; }
            needsTrigger = trigger;
            bestScore = score;
            repairPath = candidate;
        }
        return repairPath ?? doorApproach ?? NoPath("No reachable welding position in a room adjoining the leak");
    }

    private static bool TryFinishSwim(SteeringPath path, Hull room, Vector2 leak, float reach,
        float aimOffset, QueryPolicy policy, bool visibility)
    {
        if (path.Unreachable || path.HasOutdoorsNodes || !Routes.TryGetValue(path,out var route) ||
            route.BlockedDoor != null || path.Nodes.LastOrDefault() is not { } last || last.CurrentHull != room)
        { return false; }

        // Leave enough range to turn in the water. Check the rounded waypoint
        // actually followed by steering, including the final underwater sweep.
        var region = NavigationWorld.Instance.Geometry(RegionKey.Room(room),route.Shape);
        var start = last.WorldPosition;
        float distance = Vector2.Distance(start,leak);
        float radius = reach - aimOffset;
        if (radius <= 1 || distance <= radius) { return false; }
        var target = Vector2.Lerp(leak,start,(radius - 1) / distance);
        var waypoint = PathViews.Create(region,target);
        var end = waypoint.WorldPosition;
        var span = new Portal(region.ToLocal(start),region.ToLocal(end));
        if (!Submarine.RectContains(room.WorldRect,end) || Vector2.Distance(leak,end) >= radius ||
            !NavigationWorld.CanSwimAcross(region,span,route.Shape) ||
            visibility && !Visible(leak,end,region) || !policy.Endpoint(region,end,false)) { return false; }
        float cost = policy.Step(new(region,start),new(region,end));
        if (!float.IsFinite(cost)) { return false; }
        Link(last,waypoint);
        path.AddNode(waypoint);
        path.Cost += cost;
        route.RequireWater(waypoint,span);
        return true;
    }

    private static AgentShape Shape(PathFinder finder, float width, Submarine? host, Vector2 start, Vector2 end)
    {
        if (finder.GetNodePenalty?.Target is Steering steering && steering.controlledSub is Submarine sub)
        {
            return AgentShape.ForVessel(sub);
        }
        if (finder.GetSingleNodePenalty?.Target is IndoorsSteeringManager manager && manager.character?.AIController is AIController ai)
        { return AgentShape.ForCharacter(ai, width); }
        if (!finder.isCharacter)
        {
            // EventManager measures level progress from the reference entity,
            // often the centre of a player sub. Keep the point-sized footprint
            // used for the level length, but exclude its own connected hulls.
            Submarine? owner = null;
            if (NavigationWorld.Instance.Frozen && GameMain.GameSession?.EventManager?.pathFinder == finder &&
                EventManager.GetRefEntity() is { } reference && Vector2.DistanceSquared(start,reference.WorldPosition) < 1)
            { owner = reference as Submarine ?? reference.Submarine; }
            return new(0,0,0,0,false,owner);
        }
        var world = NavigationWorld.Instance;
        var crew = world.CrewShape;
        if (host != null || Hull.FindHull(start)?.Submarine != null || Hull.FindHull(end)?.Submarine != null ||
            world.OpenWaterKey(start,crew).Exterior != null || world.OpenWaterKey(end,crew).Exterior != null)
        {
            if (width <= crew.Right - crew.Left) { return crew; }
            int halfWidth = (int)Math.Ceiling(width / 2);
            return crew with { Left = -halfWidth, Right = halfWidth };
        }
        return AgentShape.Swimmer(width,width);
    }

    private static (Face? Face, Vector2 Point) Endpoint(Vector2 p, AgentShape shape, Hull? hint, QueryPolicy policy, bool first, bool visibility,
        Structure? stairs = null, SteeringPath? current = null, Submarine? preferred = null,
        Hull? workRoom = null, float reach = float.PositiveInfinity, bool requireReachability = true)
    {
        var h = workRoom ?? (shape.Character ? Hull.FindHull(p, hint) : null);
        var world = NavigationWorld.Instance;
        // For an AI these are candidates for the forward search, not
        // independent queries from the map's spawn points. This also lets
        // a prospective wall breach test the onward leg from its far side.
        requireReachability &= shape.Actor == null;
        var access = h == null ? default : world.DockingAccess(shape);
        if (workRoom == null && h != null && preferred != null && h.Submarine != preferred && preferred.entityGrid?.GetEntities(p-preferred.Position) is { } nearby)
        {
            foreach (var entity in nearby)
            {
                if (entity is Hull own && !own.Removed && Submarine.RectContains(own.WorldRect,p)) { h=own; break; }
            }
        }
        if (h != null)
        {
            h = world.RoomAt(h,p);
            var here = Project(RegionKey.Room(h));
            if (!first || !shape.Crouches || shape.Actor is not
                { AIController: HumanAIController, AnimController.InWater: false } actor ||
                actor.CurrentHull != h || Vector2.DistanceSquared(actor.WorldPosition, p) > 4 ||
                here.Face != null && !here.Face.Region.Blocked(p,p,shape,NavAction.Walk))
            { return here; }

            // A sloped window can wedge the collider in a thin subdivision
            // even when a walk face exists further along the same slope.
            // Recover only the actor's actual start through an open seam.
            float width = shape.Right - shape.Left;
            foreach (var gap in h.ConnectedGaps)
            {
                if (!gap.IsHorizontal || !gap.IsRoomToRoom || gap.ConnectedWall != null || gap.ConnectedDoor != null ||
                    Math.Abs(gap.WorldPosition.X - p.X) > 2 * width + gap.Rect.Width / 2 ||
                    Math.Abs(gap.WorldPosition.Y - p.Y) > gap.Rect.Height / 2 + width / 2 ||
                    !NavigationWorld.Usable(gap, policy.GapWidth, shape)) { continue; }
                foreach (var side in gap.linkedTo)
                {
                    if (side is not Hull other || other == h || other.Submarine != h.Submarine || other.Removed ||
                        !h.linkedTo.Contains(other) && !h.linkedTo.OfType<Hull>().Any(parent => parent.linkedTo.Contains(other)))
                    { continue; }
                    // Inset away from the overhang rather than projecting onto its edge.
                    float direction = Math.Sign(other.WorldPosition.X - gap.WorldPosition.X);
                    float insetDistance = Math.Abs(gap.WorldPosition.X - p.X) > width ? width / 2 : 2 * width;
                    var inset = new Vector2(gap.WorldPosition.X + direction * insetDistance, p.Y);
                    var entry = Project(RegionKey.Room(other), inset);
                    if (entry.Face is { Mode: NavAction.Walk } face &&
                        Vector2.DistanceSquared(p, entry.Point) <= 9 * width * width &&
                        Visible(p, entry.Point, face.Region)) { return entry; }
                }
            }
            return here;
        }
        RegionKey? tried = null;
        if (preferred != null)
        {
            var local = world.OpenWaterKey(p,shape,preferred);
            if (local.IsShell)
            {
                tried = local;
                if (Project(local) is { Face: not null } projected) { return projected; }
            }
        }
        var water = world.OpenWaterKey(p,shape);
        if (water == tried) { return Project(RegionKey.Ocean(p)); }
        var bestWater = Project(water);
        // A shell projection can fail the caller's filters even without a preferred vessel.
        return water.IsShell && bestWater.Face == null ? Project(RegionKey.Ocean(p)) : bestWater;

        (Face? Face,Vector2 Point) Project(RegionKey key, Vector2? inset = null)
        {
            var region = world.Geometry(key, shape);
            if (h == null && ExteriorObstacles.SegmentBlocked(key,p,p,shape)) { return (null,default); }
            // An item on a wall or a character lying down projects onto the nearest walkable band.
            // Never snap across a wall into an unrelated room or cave.
            float Preference(Vector2 q)
            {
                // Prefer retaining the current stair or nearby route when two projections
                // are comparable. Never move the start to a later door or another room.
                float penalty = stairs != null && region.StairsAt(q - region.Offset) != stairs ? 24 * 24 : 0;
                if (current?.CurrentNode is WayPoint n && n.CurrentHull == h)
                { penalty += Math.Min(16 * 16, Vector2.DistanceSquared(q, n.WorldPosition) * 0.01f); }
                return penalty;
            }
            float range = h == null ? Math.Max(140, (shape.High - shape.Low).Length()) : Math.Max(180, h.Rect.Height);
            var crew = !first && workRoom == null && h != null && shape.Walk &&
                shape.Actor?.AIController is HumanAIController ? policy : null;
            var goal = crew == null ? null : CrewDestination.For(shape,p);
            bool Allowed(Face face,Vector2 point) =>
                access.Allows(face) &&
                !ExteriorObstacles.SegmentBlocked(key,point,point,shape) &&
                policy.Endpoint(face,point,first) && goal?.Allows(face,point,shape) != false &&
                (!visibility || Visible(p,point,region));
            // Points inside an excluded island must never snap through its wall.
            var occupied = shape.Actor == null ? region.Project(p,0.04f).Face : null;
            if (occupied?.Allows(shape) == true && (!access.Allows(occupied) ||
                requireReachability && workRoom == null && !world.Reachable(occupied,shape)))
            {
                return (null,default);
            }
            range = Math.Min(range, reach);
            var best = region.ProjectFor(shape,inset ?? p,range,Allowed,
                stairs != null || current != null ? Preference : null,crewDestination:crew);
            // Overlapping hull plates can put an outer walking band below
            // the interior deck. Prefer a close landing on the deck over
            // repeatedly descending a ladder towards the buried band.
            // In a ballast tank the lower band may already be submerged
            // while the reachable deck still sits above the waterline.
            if (!first && workRoom == null && h != null && shape.Actor?.AIController is HumanAIController &&
                best.Face is { Mode: NavAction.Walk } floor && !floor.Has(NavTag.Stairs) &&
                region.Buried(best.Point))
            {
                var landing = region.ProjectFor(shape,p,Math.Min(range,50), (face,point) =>
                    face.Mode == NavAction.Walk && point.Y > best.Point.Y && !QueryPolicy.BelowWater(region,point) &&
                    !region.Buried(point) && Allowed(face,point) && (!requireReachability || world.Reachable(face,shape)),
                    crewDestination:crew);
                if (landing.Face != null) { return landing; }
            }
            if (!requireReachability || best.Face == null || world.Reachable(best.Face,shape)) { return best; }
            return region.ProjectFor(shape,inset ?? p,range,(face,point) => Allowed(face,point) && world.Reachable(face,shape),
                stairs != null || current != null ? Preference : null);
        }
    }

    internal static bool Visible(Vector2 a, Vector2 b, Region r, FarseerPhysics.Dynamics.Body? ignore = null)
    {
        if (Vector2.DistanceSquared(a, b) < 16) { return true; }
        var offset = r.Key.Hull?.Submarine?.Position ?? Vector2.Zero;
        var start = ConvertUnits.ToSimUnits(a - offset);
        var end = ConvertUnits.ToSimUnits(b - offset);
        return Submarine.PickBody(start, end, collisionCategory: r.Key.Hull == null ? Physics.CollisionLevel : Physics.CollisionWall,
            customPredicate: f => r.Key.Hull == null ? f.Body != ignore :
                f.Body.UserData is Structure { IsPlatform: false, StairDirection: Direction.None }) == null;
    }

    // Even when one drop is unavoidable, prefer the ladder on other legs.
    // Compare counts before travel time, including at merged search labels.
    private readonly record struct SearchCost(float Travel, int Doors = 0, int Drops = 0) : IComparable<SearchCost>
    {
        internal static readonly SearchCost Infinity = new(float.PositiveInfinity,int.MaxValue);
        public int CompareTo(SearchCost other) =>
            Doors != other.Doors ? Doors.CompareTo(other.Doors) :
            Drops != other.Drops ? Drops.CompareTo(other.Drops) : Travel.CompareTo(other.Travel);
        public static SearchCost operator +(SearchCost cost, float travel) => new(cost.Travel + travel,cost.Doors,cost.Drops);
        public static bool operator <(SearchCost a, SearchCost b) => a.CompareTo(b) < 0;
        public static bool operator >(SearchCost a, SearchCost b) => a.CompareTo(b) > 0;
        public static bool operator <=(SearchCost a, SearchCost b) => a.CompareTo(b) <= 0;
        public static bool operator >=(SearchCost a, SearchCost b) => a.CompareTo(b) >= 0;
    }

    // Parents and crossings are indices into this search's append-only lists.
    // A cheaper label must not overwrite a parent already used by another path.
    private readonly record struct Visit(Face Face, RoutePoint Node, SearchCost G, int Parent, int Exit, Door? BlockedDoor = null);

    private readonly record struct ExitBounds(int Label, float Crossing, float Remaining,
        Door? StackBlocker, int Cuts);
    private readonly record struct ExitRange(int Start, int End, Region.ClearBox Clear);

    // A suspended steering query owns its buffers until it resumes or is discarded.
    // A nested search from a callback must never see its caller's buffers.
    private sealed partial class SearchBuffers : IDisposable
    {
        // Loading and simulation can run on different threads. Only the idle,
        // cleared buffer may transfer between them.
        private static SearchBuffers? idle;
        internal bool Suspended;
        internal readonly PriorityQueue<int, SearchCost> Open = new(), Alternatives = new();
        internal readonly List<Visit> Visits = [];
        internal readonly List<int> Trail = [];
        internal readonly Dictionary<(Face, Vector2, Gap?), int> Labels = new();
        internal readonly List<SearchCost> Best = [];
        internal readonly List<ExitBounds> Bounds = [];
        internal readonly Dictionary<Face, ExitRange> Ranges = new();
        internal readonly List<Crossing> Exits = [], Clipped = [];
        internal readonly List<Portal> Parts = [];
        internal readonly Dictionary<Region, (int Start, int Count)> Lines = new();
        internal readonly List<Portal> Samples = [];
        internal readonly List<Portal> FunnelEdges = [];
        internal readonly List<Vector2> Corners = [];
        internal readonly HashSet<Region> RouteRegions = [];
        internal readonly HashSet<Gap> RouteGaps = [];
        private readonly Queue<Region> rooms = new();
        internal readonly Dictionary<Region,(Region Next, Vector2 Exit, float Tail)> TowardGoal = new();
        internal readonly Dictionary<Region,(Vector2 Exit, float Tail, int Index)> Preferred = new();

        // Follow the reverse index of baked entrances. This gives the detailed
        // search a chance to reach distant goals before spending its budget on
        // side rooms. A blocked portal never removes the alternate frontier.
        internal void PreferRooms(Region source, RoutePoint goal, QueryPolicy policy, AgentShape shape, bool approachBlockedDoors)
        {
            var target = goal.Region;
            if (source == target || source.HeightVariant || target.HeightVariant) { return; }
            rooms.Enqueue(target);
            TowardGoal.Add(target,(target,goal.World,0));
            const int roomLimit = 512;
            while (TowardGoal.Count <= roomLimit && rooms.TryDequeue(out var room))
            {
                if (room.IncomingFaces == null) { continue; }
                var next = TowardGoal[room];
                foreach (var face in room.IncomingFaces)
                {
                    var from = face.Region;
                    if (TowardGoal.ContainsKey(from)) { continue; }
                    if (GuideExit(face,room) is not Vector2 exit) { continue; }
                    // An arbitrary surcharge per room creates a jump at each
                    // crossing and repeatedly reopens labels behind the door.
                    TowardGoal.Add(from,(room,exit,next.Tail + policy.MinimumTravelCost(exit,next.Exit)));
                    if (from == source)
                    {
                        for (var r = source; r != target;)
                        {
                            var step = TowardGoal[r];
                            Preferred.Add(r,(step.Exit,step.Tail,Preferred.Count));
                            r = step.Next;
                        }
                        Preferred.Add(target,(goal.World,0,Preferred.Count));
                        return;
                    }
                    rooms.Enqueue(from);
                }
            }

            // This is an ordering hint only. The detailed search still tests
            // all passages, including alternative approaches to the same door.
            Vector2? GuideExit(Face face, Region room)
            {
                var from = face.Region;
                foreach (ref readonly var link in face.StaticExits.AsSpan())
                {
                    if (link.To.Region != room) { continue; }
                    // A baked shortcut may depend on a remote switch. Do not
                    // invoke custom access callbacks during the reverse walk.
                    if (!approachBlockedDoors && link.Gap is
                        { ConnectedDoor: { HasIntegratedButtons: false, CanBeTraversed: false } } gap &&
                        policy.NativeDoorAccess && !NavigationWorld.Usable(gap,policy.GapWidth,shape)) { continue; }
                    return from.ToWorld(link.Via);
                }
                // A platform drop can also appear in the incoming index, even
                // above a closed hatch. Use the same live test as expansion.
                if (from.Drops.ContainsKey(face))
                {
                    foreach (var drop in NavigationWorld.Instance.PlatformExits(face,shape))
                    {
                        if (drop.To.Region == room) { return drop.Via; }
                    }
                }
                return null;
            }
        }

        internal static SearchBuffers Rent()
        {
            return Interlocked.Exchange(ref idle, null) ?? new();
        }

        public void Dispose()
        {
            // Avoid retaining the high-water mark of unusually large ocean searches.
            if (Suspended || idle != null || Visits.Count > 16384 || Exits.Count > 16384) { return; }
            Open.Clear();
            offsets.Clear();
            gates.Clear();
            capturedExits = 0;
            Alternatives.Clear();
            Visits.Clear();
            Trail.Clear();
            Labels.Clear();
            Best.Clear();
            Bounds.Clear();
            Ranges.Clear();
            Exits.Clear();
            Clipped.Clear();
            Parts.Clear();
            Lines.Clear();
            Samples.Clear();
            FunnelEdges.Clear();
            Corners.Clear();
            RouteRegions.Clear();
            RouteGaps.Clear();
            rooms.Clear();
            TowardGoal.Clear();
            Preferred.Clear();
            Interlocked.CompareExchange(ref idle, this, null);
        }
    }

    private static SteeringPath NoPath(string reason)
    {
        var result = new SteeringPath(true);
        Failures.Add(result, $"[Abandoned] {reason}");
        return result;
    }

    private static SteeringPath SearchHelmExit(Vector2 start, Vector2 end, Level level, AgentShape shape,
        QueryPolicy policy, bool visibility, string reason)
    {
        var (sourceFace, sourcePoint) = Endpoint(start, shape, null, policy, true, visibility);
        var world = NavigationWorld.Instance;
        if (sourceFace == null && world.Frozen && shape.Vessel != null && !world.SegmentFits(start,start,shape))
        {
            // The expanded seabed can cover an entire tile. Look across its
            // boundary within the normal projection radius. Only leave existing
            // overlaps; never enter another solid on the way to open water.
            var spans = new List<(float Start,float End)>();
            foreach (var (face, point) in world.ClosestOceanPoints(start, level, shape))
            {
                if (Vector2.DistanceSquared(start,point) > (shape.High - shape.Low).LengthSquared()) { break; }
                if (!policy.Endpoint(face,point,true) || !Visible(start,point,face.Region) ||
                    ExteriorObstacles.Blocked(start,point,shape)) { continue; }
                spans.Clear();
                world.OceanClearanceBlocked(start,point,shape,spans,checkBakedHull:true);
                if (spans.Count == 0 || spans.Exists(hit => hit.Start > 0 || hit.End >= 1)) { continue; }
                (sourceFace,sourcePoint) = (face,point);
                break;
            }
        }
        if (sourceFace == null) { return NoPath("No visible traversable start for this vessel"); }
        var source = (Face: sourceFace, Point: sourcePoint);
        // A grounded vessel can project just a few metres onto the clearance
        // boundary. Vanilla slows down within 500 units of that node, sometimes
        // before the boat has enough buoyancy to leave the bottom. Continue the
        // same escape direction into clear water, never across another obstacle.
        var outward = sourcePoint - start;
        if (outward.LengthSquared() > 1 && !world.SegmentFits(start,start,shape))
        {
            var aim = sourcePoint + Vector2.Normalize(outward) * 500;
            var recovery = Endpoint(aim,shape,null,policy,true,visibility);
            if (recovery.Face != null && Vector2.DistanceSquared(aim,recovery.Point) < 1 &&
                world.SegmentFits(sourcePoint,recovery.Point,shape))
            { source = (recovery.Face,recovery.Point); }
        }
        // A passage marker on the ceiling starts the visibility ray on the
        // barrier itself. The ocean mesh still keeps the entire hull below it.
        var barrier = end.Y == level.Size.Y ? level.TopBarrier : null;
        foreach (var target in world.ClosestOceanPoints(end, level, shape))
        {
            if (policy.Budget.Exhausted) { break; }
            var region = target.Face.Region;
            if (!policy.Endpoint(target.Face, target.Point, false) ||
                visibility && !Visible(end, target.Point, region, barrier)) { continue; }
            var path = SearchRoute(start, target.Point, shape, policy, reason, false, null, source, target);
            if (path.Unreachable && source.Point != sourcePoint)
            {
                source = (sourceFace,sourcePoint);
                path = SearchRoute(start, target.Point, shape, policy, reason, false, null, source, target);
            }
            if (!path.Unreachable) { return path; }
        }
        return NoPath("No reachable exit point for this vessel");
    }

    private readonly record struct DoorRetry(Submarine? Home, (Face Face, Vector2 Point) Source, (Face Face, Vector2 Point) Target)
    {
        internal SteeringPath TryApproach(Vector2 start, Vector2 end, AgentShape shape, QueryPolicy policy,
            string reason, SteeringPath failure, SteeringRequest? request)
        {
            if (!request.HasValue) { return failure; }
            var path = SearchCorridor(start,end,shape,policy,reason,Home,Source,Target,approachBlockedDoors:true,request:request);
            return Routes.TryGetValue(path,out var route) && (route.BlockedDoor != null || route.HasContinuation) ? path : failure;
        }
    }

    private static SteeringPath Search(Vector2 start, Vector2 end, AgentShape shape, Hull? startHull, QueryPolicy policy, bool visibility, string reason,
        Structure? currentStairs, SteeringPath? currentPath, bool directSwim, out DoorRetry? retry, Hull? workRoom = null,
        float reach = float.PositiveInfinity, (Face Face, Vector2 Point)? dockingSource = null, bool deferDoors = false,
        WeldingPosition? welding = null, SteeringRequest? request = null)
    {
        retry = null;
        if (policy.Budget.Exhausted) { return NoPath(policy.Budget.Failure); }
        var home = shape.Actor?.CurrentHull?.Submarine ?? shape.Actor?.Submarine;
        var hint = startHull ?? shape.Actor?.CurrentHull;
        var resume = request is { } live && currentPath != null ? TakeSearch(currentPath, live, start, policy) : null;
        if (resume == null && dockingSource == null && shape.Character && Hull.FindHull(start, hint) is Hull origin &&
            NavigationWorld.Instance.IsDockingPassage(origin))
        { return SearchDockingExit(origin); }
        var source = resume?.Source ?? dockingSource ?? Endpoint(start, shape, hint, policy, true, visibility, currentStairs, currentPath,home);
        var target = resume?.Target ?? (welding is { } spot ? (Face: (Face?)spot.Face, Point: spot.Point) :
            Endpoint(end, shape, null, policy, false, visibility, preferred:home, workRoom:workRoom, reach:reach));
        if (source.Face == null) { return NoPath("No visible traversable start for this agent or start filter"); }
        // An exterior door's center can be just beyond the room and inside the
        // hull plating. Repair from the adjoining room, without routing through
        // the door or relaxing the caller's visibility and interaction checks.
        if (NavigationSettings.Crew && target.Face == null && workRoom == null && home != null &&
            shape.Actor?.AIController is HumanAIController human &&
            human.ObjectiveManager.GetActiveObjective() is AIObjectiveGoTo { Target: Item item } approach &&
            item.Submarine == home && Vector2.DistanceSquared(item.WorldPosition,end) < 4 &&
            item.GetComponent<Door>()?.LinkedGap is { IsRoomToRoom: false } opening &&
            human.ObjectiveManager.GetFirstActiveObjective<AIObjectiveRepairItem>()?.Item == item &&
            opening.linkedTo.OfType<Hull>().FirstOrDefault(h => h.Submarine == home) is Hull room)
        {
            target = Endpoint(end,shape,null,policy,false,visibility,preferred:home,workRoom:room,reach:approach.CloseEnough);
        }
        // Actor projections already ignore structural reachability. A retry
        // through a locked door cannot create a missing interaction stance.
        if (shape.Actor != null && target.Face == null && workRoom == null)
        {
            policy.MissingDestination = true;
            return NoPath("No visible traversable destination for this agent or end filter");
        }
        if (shape.Actor != null && target.Face != null && workRoom == null && dockingSource == null &&
            NavigationWorld.Instance.IsolatedDestination(source.Face,target.Face,shape))
        {
            policy.IsolatedDestination = true;
            if (policy.AllowSegments && request is { } steering && ObstacleGoal(shape,policy,end) != null)
            {
                if (resume == null &&
                    ApproachWall(start,end,shape,policy,visibility,reason,steering,source,target) is { } approachPath)
                { return approachPath; }
                // A closed door can be the first barrier even when a later
                // wall isolates the destination from the entire room graph.
                return SearchCorridor(start,end,shape,policy,reason,home,(source.Face,source.Point),
                    (target.Face,target.Point),approachBlockedDoors:true,request:steering,resume:resume);
            }
            return NoPath("Destination isolated from the current room");
        }
        if (request.HasValue && target.Face != null && (resume?.ApproachDoors ?? (target.Face.Region != source.Face.Region &&
            policy.CanApproachBlockedDoors && NavigationWorld.Instance.IsSealedByDoors(target.Face.Region,shape,policy.GapWidth))))
        {
            return SearchCorridor(start, end, shape, policy, reason, home, (source.Face, source.Point),
                (target.Face, target.Point), approachBlockedDoors:true, request:request, resume:resume);
        }
        var path = target.Face == null
            ? NoPath("No visible traversable destination for this agent or end filter")
            : resume != null
                ? SearchCorridor(start,end,shape,policy,reason,home,resume.Source,resume.Target,request:request,resume:resume)
                : SearchRoute(start, end, shape, policy, reason, directSwim, home,
                    (source.Face, source.Point), (target.Face, target.Point), request);
        if (!request.HasValue || !path.Unreachable || !policy.CanApproachBlockedDoors) { return path; }
        if (target.Face == null)
        {
            target = Endpoint(end, shape, null, policy, false, visibility, preferred:home,
                workRoom:workRoom, reach:reach, requireReachability:false);
        }
        if (target.Face == null) { return path; }
        var fallback = new DoorRetry(home,(source.Face,source.Point),(target.Face,target.Point));
        if (deferDoors) { retry = fallback; return path; }
        return fallback.TryApproach(start,end,shape,policy,reason,path,request);

        SteeringPath SearchDockingExit(Hull origin)
        {
            // All hatch candidates must be priced to the same destination.
            policy.AllowSegments = false;
            SteeringPath? best = null, approach = null;
            foreach (var exit in NavigationWorld.Instance.DockingExits(origin, shape, policy.GapWidth))
            {
                if (policy.Budget.Exhausted) { break; }
                var anchor = exit.Anchor;
                var region = anchor.Face.Region;
                var portal = region.ToWorld(anchor.Portal);
                var landing = region.ToWorld(anchor.Point);
                if (region.Blocked(landing,landing,shape,anchor.Face.Mode) ||
                    !policy.Endpoint(anchor.Face, landing, first: true)) { continue; }
                var approachPoint = exit.Middle?.WorldPosition ?? start;
                float extra = policy.MinimumTravelCost(start, approachPoint) + policy.MinimumTravelCost(approachPoint, portal);
                bool blocked = !NavigationWorld.Usable(exit.Hatch, policy.GapWidth, shape) ||
                    !float.IsFinite(policy.Step(new(region, approachPoint), new(region, portal, exit.Hatch),
                        new RoutePoint(region, exit.Approach.WorldPosition)));
                if (blocked && (!request.HasValue || !policy.CanApproachBlockedDoors || exit.Hatch.ConnectedDoor is not { CanBeTraversed: false } door ||
                    ObstacleSteering.AlreadyTried(shape.Actor,door.Item))) { continue; }
                var path = blocked ? new SteeringPath() :
                    Search(landing, end, shape, region.Key.Hull, policy, visibility, reason, null, null,
                        directSwim, out _, workRoom, reach, (anchor.Face, landing), welding: welding);
                if (path.Unreachable) { continue; }
                path.Cost += extra;
                Routes.TryGetValue(path, out var route);
                bool stopsAtDoor = blocked || route?.BlockedDoor != null;
                var previous = stopsAtDoor ? approach : best;
                if (previous != null && path.Cost >= previous.Cost) { continue; }

                var hatch = PathViews.Location(portal, exit.Approach.Submarine, exit.Approach);
                hatch.ConnectedGap = blocked ? null : exit.Hatch;
                hatch.Ladders = region.LadderAt(anchor.Point) ?? path.Nodes.FirstOrDefault()?.Ladders;
                if (path.Nodes.FirstOrDefault() is WayPoint next) { Link(hatch, next); }
                path.Nodes.Insert(0, hatch);
                if (exit.Middle is Gap middle)
                {
                    var transition = PathViews.Location(approachPoint, exit.Approach.Submarine, exit.Approach);
                    transition.ConnectedGap = middle;
                    Link(transition, hatch);
                    path.Nodes.Insert(0, transition);
                }
                if (route == null)
                {
                    route = new(shape, [region], [], $"[Docking] {reason}", exit.Hatch.ConnectedDoor);
                    Routes.Add(path, route);
                }
                route.AddDockingExit(origin, exit, blocked);
                if (stopsAtDoor) { approach = path; }
                else { best = path; }
            }
            return best ?? approach ?? NoPath("No reachable hatch from the docking passage");
        }
    }

    private static SteeringPath SearchRoute(Vector2 start, Vector2 end, AgentShape shape, QueryPolicy policy, string reason,
        bool directSwim, Submarine? home, (Face Face, Vector2 Point) source, (Face Face, Vector2 Point) target,
        SteeringRequest? request = null)
    {
        RoutePoint src = new(source.Face.Region, source.Point), dst = new(target.Face.Region, target.Point);
        SteeringPath? direct = null;
        if (src.Region == dst.Region && src.Region.Key.Hull is Hull room)
        {
            if (!src.Region.Blocked(src.World,dst.World,shape))
            {
                float cost = policy.DirectCost(src,dst);
                if (float.IsFinite(cost))
                {
                    direct = Straight(cost,[src.Region],shape,src,dst);
                    if (cost <= policy.MinimumTravelCost(src.World,dst.World)) { return direct; }
                }
            }
            // A low ceiling can split a single walking triangle for a standing actor.
            // Bound the standing search with a feasible crouch, before it exhausts
            // the vessel and the ocean looking for a detour or a blocked door.
            else if (!shape.Crouches && shape.Actor is { AnimController.InWater: false } &&
                room.WaterVolume <= 0 && room.Submarine != null && NavigationWorld.Instance.Frozen &&
                source.Face.Mode == NavAction.Walk && target.Face.Mode == NavAction.Walk &&
                shape.Crouching() is AgentShape low)
            {
                var world = NavigationWorld.Instance;
                var layer = world.Geometry(src.Region.Key,low);
                // With an explicit end predicate only try the original points.
                // If either needs projection, defer to the full crouched search.
                var shift = policy.HasEndFilter ? Vector2.Zero : Vector2.UnitY * (low.WalkOffset - shape.WalkOffset);
                float tolerance = policy.HasEndFilter ? 0 : 1;
                // Under a beam the standing projection can land behind the actor.
                // A crouched collider is already at the lower support height.
                bool crouchedStart = !policy.HasEndFilter && shape.Actor.AnimController.ColliderIndex == 1 &&
                    shape.Actor.CurrentHull == room && Vector2.DistanceSquared(shape.Actor.WorldPosition,start) <= 4;
                var entry = layer.Project(crouchedStart ? start : src.World + shift,tolerance);
                RoutePoint a = new(layer,crouchedStart ? entry.Point : src.World + shift), b = new(layer,dst.World + shift);
                if ((!policy.HasEndFilter || src.World == start && dst.World == end) &&
                    entry.Face is { Mode: NavAction.Walk } first && first.Allows(low) &&
                    !layer.Blocked(a.World,b.World,low) &&
                    layer.Project(b.World,tolerance).Face is { Mode: NavAction.Walk } last && last.Allows(low))
                {
                    float cost = policy.DirectCrouchCost(a,b);
                    if (float.IsFinite(cost)) { direct = Straight(cost,[layer],low,a,b); }
                }
            }
        }
        if ((directSwim || policy.DistanceOnly) && src.Region.Key.IsOcean && dst.Region.Key.IsOcean)
        {
            var tiles = new List<Region> { src.Region };
            if (NavigationWorld.Instance.SegmentFits(src.World,dst.World,shape,tiles))
            {
                float cost = policy.Step(src,dst);
                if (float.IsFinite(cost)) { return Straight(cost, tiles.Append(dst.Region).Distinct().ToArray(),shape,src,dst); }
            }
        }
        return SearchCorridor(start, end, shape, policy, reason, home, source, target, direct:direct, request:request);

        SteeringPath Straight(float length, Region[] regions, AgentShape posture, RoutePoint first, RoutePoint last)
        {
            var path = new SteeringPath { Cost = length };
            Add(path,first.Region,first.World);
            AddDescent(path,last.Region,last.World,posture);
            string label = posture.Crouches && !shape.Crouches ? $"[Crouch] {reason}" : reason;
            Routes.Add(path,new(posture,regions,[],$"[Direct] {label}") { TravelCost = length });
            return path;
        }
    }

    private static SteeringPath SearchCorridor(Vector2 start, Vector2 end, AgentShape shape, QueryPolicy policy, string reason,
        Submarine? home, (Face Face, Vector2 Point) source, (Face Face, Vector2 Point) target,
        bool approachBlockedDoors = false, SteeringPath? direct = null, SteeringRequest? request = null,
        SuspendedSearch? resume = null)
    {
        RoutePoint src = new(source.Face.Region, source.Point), dst = new(target.Face.Region, target.Point);
        bool aquatic = shape.Character && !shape.Walk && !shape.Climb;
        static bool Wet(RoutePoint point) =>
            point.Region.Key.Hull == null || QueryPolicy.BelowWater(point.Region,point.World);
        if (aquatic && (!Wet(src) || !Wet(dst))) return NoPath("Swimmer endpoint above the current waterline");
        var budget = policy.Budget;
        // A live auxiliary leg can start exactly on the slice boundary. Seed
        // its queue so the next tick starts here, without replaying earlier legs.
        if (budget.Exhausted && (direct != null || !request.HasValue)) { return direct ?? NoPath(budget.Failure); }
        // Price cuttable stacks alongside ordinary routes, before a failed
        // search can exhaust the face budget. Only clipping sees this shape.
        var passageShape = shape with { PlanStackCuts = policy.AllowSegments && CanClearObstacle(shape,policy) };
        var obstacleGoal = request.HasValue && (approachBlockedDoors || passageShape.PlanStackCuts)
            ? ObstacleGoal(shape,policy,end) : null;
        var crewGoal = request is { GoalEntity: not null } && resume?.Wall == null &&
            dst.Region.Key.Hull != null && shape.Walk ? CrewDestination.For(shape,end) : null;
        // Use the same clearance on the final segment as on the landing.
        // In particular a drained Walk | Swim deck can require crouching.
        var landingMode = crewGoal.HasValue
            ? dst.Region.DestinationMode(target.Face,target.Point,shape,policy) : target.Face.Mode;
        int finish = -1;
        var bestFinish = direct == null ? SearchCost.Infinity : new SearchCost(direct.Cost);
        var targetFrame = dst.Region.Key.Frame;
        bool preferVessel = home != null && src.Region.Key.Frame == home && targetFrame != null && (targetFrame == home || home.IsConnectedTo(targetFrame));
        var corridor = preferVessel ? null : resume?.Corridor ?? NavigationWorld.Instance.Corridor(src.Region.Key,dst.Region.Key,shape,policy.GapWidth,start,end,
            ignoreDoorAccess:approachBlockedDoors);
        if (!preferVessel && corridor == null) { return direct ?? NoPath("Disconnected rooms or sea tiles"); }
        using var buffers = resume?.Buffers ?? SearchBuffers.Rent();
        if (resume == null && preferVessel && targetFrame == home && NavigationWorld.Instance.Frozen && shape.Character &&
            src.Region != dst.Region && policy.EstimatesTravelTime)
        { buffers.PreferRooms(src.Region,dst,policy,shape,approachBlockedDoors); }
        bool guided = buffers.Preferred.Count > 0;
        const int roomsPerSegment = 4;
        bool canSegment = policy.AllowSegments && !approachBlockedDoors &&
            buffers.Preferred.Count >= roomsPerSegment + 3;
        // The room guide estimates the number of door checks. Allocate only
        // on the first native check and keep the results local to this query.
        policy.ExpectedDoors = canSegment ? roomsPerSegment : Math.Min(buffers.Preferred.Count,64);
        bool partial = false;
        var open = buffers.Open;
        var alternatives = buffers.Alternatives;
        var best = buffers.Best;
        var visits = buffers.Visits;
        if (resume == null)
        {
            visits.Add(new(source.Face, src, default, -1, -1));
            buffers.Labels.Add((source.Face,src.World,src.Gap),0);
            best.Add(default);
            open.Enqueue(0,new(policy.MinimumTravelCost(source.Point,target.Point)));
        }
        var crossings = buffers.Ranges;
        // Exits are fully materialized for one face before the next expansion.
        var parts = buffers.Parts;
        var equipment = buffers.Lines;
        var access = NavigationWorld.Instance.DockingAccess(shape);
        var incoming = dst.Region.IncomingFaces;
        bool checkEntries = incoming != null && src.Region == dst.Region && policy.CanBoundEntries &&
            NavigationWorld.Instance.HasOnlyBakedEntrances(dst.Region);
        var entryBound = SearchCost.Infinity;
        bool paused = false;
        int nearest = resume?.Nearest ?? 0;
        float distance = Vector2.DistanceSquared(visits[nearest].Node.World,end);
        Explore(open, true);
        // The guide is only an ordering hint. Restore ordinary A* priorities
        // before comparing any remaining detours with the first complete path.
        if (!paused && guided && !RefinementComplete())
        {
            while (open.TryDequeue(out int index, out _))
            {
                var v = visits[index];
                alternatives.Enqueue(index,v.G + buffers.Bounds[v.Exit].Remaining);
            }
        }
        // Resume at the exits from the proposed corridor while they can improve the route.
        if (!paused && !RefinementComplete()) { Explore(alternatives, false); }

        bool RefinementComplete() => partial || finish >= 0 && obstacleGoal != null && visits[finish].BlockedDoor != null ||
            guided && finish >= 0 && bestFinish.Doors == 0 && crossings.Count >= RefinementFaceLimit &&
            !approachBlockedDoors && policy.PlainInterior &&
            resume?.SawHazard != true && !policy.SawHazard && policy.Environment is not { Combat.Known.Count: > 0 };

        // End on a verified walking step inside a room. Never split a hatch,
        // ladder, drop or stair transition. Leave at least two rooms for the
        // final leg, whose endpoint still has to pass the caller's end filter.
        bool CanHandOff(in Visit visit)
        {
            var point = visit.Node;
            var room = point.Region;
            if (visit.Parent < 0 || visit.Face.Mode != NavAction.Walk || point.Gap != null ||
                resume?.SawHazard == true || policy.SawHazard ||
                !buffers.Preferred.TryGetValue(room,out var guide) || guide.Index < roomsPerSegment ||
                guide.Index >= buffers.Preferred.Count - 2 || visits[visit.Parent].Node.Region != room ||
                buffers.Exits[visit.Exit].Action || QueryPolicy.BelowWater(room,point.World) ||
                Vector2.DistanceSquared(src.World,point.World) < 400 * 400) { return false; }
            var local = room.ToLocal(point.World);
            return room.LadderAt(local) == null && room.StairsAt(local) == null;
        }

        void ClearCrossings(Face face, Region.ClearBox clear, AgentShape shape)
        {
            buffers.Clipped.Clear();
            var world = NavigationWorld.Instance;
            if (face.Region.Platforms != null) { world.AddSwimCrossings(face,shape,buffers.Clipped); }
            int overhang = shape.GroundedHalfSize.X - shape.GroundedHalfSize.Y;
            // Keep the normal ordering of live platform drops ahead of baked
            // exits without allocating the full dynamic crossing iterator.
            if (!face.Region.Obsolete && face.StaticExits is { } local &&
                world.HasOnlyBakedExits(face,shape))
            {
                if (face.Region.Platforms != null && face.Region.Drops.TryGetValue(face,out var drops))
                {
                    foreach (var drop in drops)
                    {
                        if (NavigationWorld.TryPlatformExit(face.Region,shape,drop,out var landing)) { Clip(landing); }
                    }
                }
                foreach (var c in local)
                {
                    if (!NavigationWorld.ResolveExit(face,c,shape,policy.GapWidth,approachBlockedDoors,out var exit)) { continue; }
                    if (exit.IsPassageSpan)
                    {
                        if (!NavigationWorld.PassageParts(face,exit,shape,parts,out var delta)) { continue; }
                        foreach (var part in parts)
                        {
                            if (NavigationWorld.PassagePoint(face,exit,shape,part,delta,out var point))
                            { buffers.Clipped.Add(point); }
                        }
                    }
                    else { Clip(exit); }
                }
                return;
            }
            foreach (var crossing in world.Crossings(face, shape, policy.GapWidth, start, end,
                ignoreDoorAccess:approachBlockedDoors))
            { Clip(crossing); }

            void Clip(Crossing crossing)
            {
                if (!crossing.To.Allows(shape)) { return; }
                if (crossing.Drop is { } drop && budget.DeferDrop(drop)) { return; }
                if (crossing.Action || crossing.Edge.A == crossing.Edge.B)
                {
                    buffers.Clipped.Add(crossing);
                    return;
                }
                if (crossing.To.Region == face.Region && crossing.To.Mode == face.Mode &&
                    clear.Covers(crossing.Edge.A,crossing.Edge.B))
                { buffers.Clipped.Add(crossing with { Landing = crossing.Edge.Middle }); }
                else
                {
                    face.Region.ClearParts(crossing.Edge,shape,face.Mode,parts,crossing.To);
                    foreach (var part in parts)
                    { buffers.Clipped.Add(crossing with { Edge = part, Landing = part.Middle }); }
                }

                // Either end of a long grounded collider can rest on a tread.
                // Offset the center, not the baked triangles. Check the entire
                // swept footprint on both sides of each candidate as usual.
                if (overhang <= 0 || face.Mode != NavAction.Walk || crossing.To.Mode != NavAction.Walk ||
                    face.Region.StairsAt(face.Region.ToLocal(crossing.Edge.Middle)) == null) { return; }
                for (int side = -1; side <= 1; side += 2)
                {
                    var shifted = crossing.Edge.Offset(new(side * overhang,0));
                    if (crossing.Gap is Gap gap && !NavigationWorld.ClipOpening(shifted,gap,shape,out shifted)) { continue; }
                    face.Region.ClearParts(shifted,shape,face.Mode,parts,crossing.To);
                    foreach (var part in parts)
                    {
                        var at = part.Middle;
                        buffers.Clipped.Add(crossing with { Edge = new(at,at), Landing = at, Action = true });
                    }
                }
            }
        }

        ExitRange Exits(Face face)
        {
            var output = buffers.Exits;
            int offset = output.Count;
            ReadOnlySpan<Portal> lines = default;
            var region = face.Region;
            if (shape.Actor != null && region.Key.Hull != null)
            {
                if (!equipment.TryGetValue(region,out var slice))
                {
                    int startIndex = buffers.Samples.Count;
                    policy.AddEnvironmentLines(region,buffers.Samples);
                    equipment[region] = slice = (startIndex,buffers.Samples.Count - startIndex);
                }
                lines = CollectionsMarshal.AsSpan(buffers.Samples).Slice(slice.Start,slice.Count);
                // Equipment can overlap a broad walking triangle without an edge of its own.
                foreach (var line in lines)
                {
                    if (!face.Clip(region.ToLocal(line.A), region.ToLocal(line.B), out float lo, out float hi)) { continue; }
                    Sample(line,lo);
                    if (hi == lo) { continue; }
                    Sample(line,hi);
                    float rise = line.B.Y - line.A.Y;
                    if (Math.Abs(rise) <= 1) { continue; }
                    float first = (src.World.Y - line.A.Y) / rise, last = (dst.World.Y - line.A.Y) / rise;
                    if (first > lo && first < hi) { Sample(line,first); }
                    if (last > lo && last < hi && last != first) { Sample(line,last); }
                }
            }
            var clear = region.Key.Hull != null && policy.PlainInterior ? region.ClearArea(face,shape) : default;
            ClearCrossings(face,clear,passageShape);
            // Two near-horizontal courses through the middle of an unobstructed
            // walking band create separate labels all along the same floor.
            bool flat = face.Mode == NavAction.Walk && lines.Length == 0 && region.Platforms == null &&
                clear.Max.Y - clear.Min.Y == 2 * Region.WalkBandHalfHeight && src.World.Y == dst.World.Y;
            foreach (ref readonly var crossing in CollectionsMarshal.AsSpan(buffers.Clipped))
            {
                // Give open portals a crossing on the direct course as well as their midpoint.
                bool plain = !crossing.Action && crossing.Gap == null && crossing.ArrivalGap == null &&
                    crossing.Via == crossing.Landing;
                if (plain && shape.Character && crossing.To.Mode == face.Mode)
                {
                    // A refresh can start on a shared edge. TryIntersect excludes
                    // endpoint hits, and the midpoint may be several decks away.
                    if (face == source.Face && face.Mode == NavAction.Walk)
                    {
                        var at = MeshMath.Closest(crossing.Edge.A,crossing.Edge.B,src.World);
                        if (Vector2.DistanceSquared(at,src.World) <= 0.0001f && Vector2.DistanceSquared(at,crossing.Via) > 1)
                        { output.Add(crossing with { Entry = at, Landing = at }); }
                    }
                    if (crossing.Edge.TryIntersect(src.World, dst.World, out var point) &&
                        Vector2.DistanceSquared(point, crossing.Via) > 1)
                    {
                        bool centered = flat && crossing.To.Region == region &&
                            Math.Abs(crossing.Edge.A.Y - crossing.Edge.B.Y) == 2 * Region.WalkBandHalfHeight &&
                            Math.Abs(point.Y - crossing.Via.Y) <= Region.WalkBandHalfHeight / 2;
                        var other = centered ? region.ClearArea(crossing.To,shape) : default;
                        if (!centered || other.Min.Y != clear.Min.Y || other.Max.Y != clear.Max.Y)
                        { output.Add(crossing with { Entry = point, Landing = point }); }
                    }
                }
                if (plain)
                {
                    foreach (var line in lines)
                    {
                        if (crossing.Edge.TryIntersect(line.A,line.B,out var entry) &&
                            Vector2.DistanceSquared(entry,crossing.Via) > 1)
                        { output.Add(crossing with { Entry = entry, Landing = entry }); }
                    }
                }
                output.Add(crossing);
            }
            // Different exits can land on the same label. Resolve the exact key
            // and distance bounds once, then use indices for every incoming path.
            int accepted = offset;
            for (int i = offset; i < output.Count; i++)
            {
                ref readonly var c = ref CollectionsMarshal.AsSpan(output)[i];
                Door? blocker = null;
                int cuts = 0;
                if (c.Gap is Gap gap)
                {
                    if (NavigationWorld.StackDoors(gap,c.Via,passageShape) is { } doors)
                    {
                        if (!policy.AllowsStack(region,c.Via,doors,passageShape,out blocker,out cuts,obstacleGoal)) { continue; }
                    }
                    // Provisional clearance never grants access to a standalone door.
                    else if (passageShape.PlanStackCuts && gap.IsHorizontal && gap.IsRoomToRoom &&
                        !NavigationWorld.Usable(gap,policy.GapWidth,shape,approachBlockedDoors))
                    { continue; }
                }
                if (accepted != i) { output[accepted] = c; }
                accepted++;
                ref int label = ref CollectionsMarshal.GetValueRefOrAddDefault(buffers.Labels,
                    (c.To,c.Landing,c.ArrivalGap ?? c.Gap),out bool known);
                if (!known) { label = best.Count; best.Add(SearchCost.Infinity); }
                buffers.Bounds.Add(new(label,policy.MinimumTravelCost(c.Via,c.Landing),
                    policy.MinimumTravelCost(c.Landing,target.Point),blocker,cuts));
            }
            if (accepted < output.Count) { output.RemoveRange(accepted,output.Count-accepted); }
            return new(offset,output.Count,clear);

            void Sample(Portal line,float t)
            {
                var point = Vector2.Lerp(line.A,line.B,t);
                output.Add(new(face,new(point,point),point));
            }
        }

        // Every detour must return through one of these exact landing states.
        // Once all have labels, a more expensive prefix cannot improve any of
        // them, even if the rest of the detour were free.
        SearchCost EntryBound()
        {
            SearchCost bound = default;
            foreach (var face in incoming!)
            {
                if (!face.Allows(shape) || !access.Allows(face)) { continue; }
                if (!crossings.TryGetValue(face,out var range)) { return SearchCost.Infinity; }
                for (int i = range.Start; i < range.End; i++)
                {
                    var c = buffers.Exits[i];
                    if (c.To.Region != dst.Region) { continue; }
                    var cost = best[buffers.Bounds[i].Label];
                    if (cost > bound) { bound = cost; }
                }
            }
            return bound;
        }

        void Explore(PriorityQueue<int,SearchCost> queue, bool preferCorridor)
        {
            while (queue.TryDequeue(out int current, out var priority))
            {
                if (priority >= bestFinish) { break; }
                var v = visits[current];
                if (v.Exit >= 0 && v.G != best[buffers.Bounds[v.Exit].Label]) { continue; }
                if (v.Face.Region != dst.Region && v.G >= entryBound) { continue; }
                if (!budget.TryVisit()) { break; }
                // A live cutter request ends at the first obstruction. Never expand
                // a hypothetical landing on its other side.
                if (obstacleGoal != null && v.BlockedDoor != null)
                {
                    finish = current;
                    bestFinish = priority;
                    break;
                }
                // Only settled labels reached without a hypothetical door breach
                // are valid temporary destinations. Keep the best across slices.
                if (request.HasValue && v.G.Doors == 0)
                {
                    float d = Vector2.DistanceSquared(v.Node.World,end);
                    if (d < distance || d == distance && v.G < visits[nearest].G)
                    { nearest = current; distance = d; }
                }
                if (canSegment && preferCorridor && v.G.Doors == 0 && CanHandOff(v))
                {
                    finish = current;
                    bestFinish = v.G;
                    dst = v.Node;
                    partial = true;
                    break;
                }
                if (v.Face == target.Face)
                {
                    var cost = landingMode == null || v.Face.Region.Blocked(v.Node.World,dst.World,shape,landingMode) ||
                        ExteriorObstacles.SegmentBlocked(v.Face.Region.Key,v.Node.World,dst.World,shape)
                        ? SearchCost.Infinity : v.G + policy.Step(v.Node, dst);
                    if (float.IsFinite(cost.Travel) && cost < bestFinish) { finish = current; bestFinish = cost; }
                    if (guided && preferCorridor && finish >= 0)
                    {
                        // There may be a safer final approach within the target face.
                        alternatives.Enqueue(current,v.G + buffers.Bounds[v.Exit].Remaining);
                        break;
                    }
                    if (v.G >= bestFinish) { continue; }
                }
                if (!crossings.TryGetValue(v.Face, out var exits))
                {
                    if (RefinementComplete()) { break; }
                    // Spend the extra faces on finding a feasible route. Once one
                    // exists, keep relaxing known exits without growing the search.
                    if (shape.Character && crossings.Count >= SearchBudget.InitialFaceLimit &&
                        bestFinish.Doors == 0) { continue; }
                    if (!budget.TryExpand())
                    {
                        if (!request.HasValue || finish >= 0 || direct != null) { continue; }
                        // Retry this exact expansion, with its original queue and
                        // priority. Do not demote the rest of the guided frontier.
                        queue.Enqueue(current,priority);
                        paused = true;
                        return;
                    }
                    crossings[v.Face] = exits = Exits(v.Face);
                }
                // Only Exits grows these lists. Visits and the queues can still grow
                // during relaxation without invalidating the three spans below.
                var exitSpan = CollectionsMarshal.AsSpan(buffers.Exits);
                var boundSpan = CollectionsMarshal.AsSpan(buffers.Bounds);
                var costs = CollectionsMarshal.AsSpan(best);
                for (int index = exits.Start; index < exits.End; index++)
                {
                    ref readonly var bounds = ref boundSpan[index];
                    ref var knownCost = ref costs[bounds.Label];
                    if (knownCost <= v.G) { continue; }
                    ref readonly var c = ref exitSpan[index];
                    var crossingPoint = c.Via;
                    var lowerBound = v.G + policy.ApproachBound(v.Node,crossingPoint) + bounds.Crossing;
                    if (lowerBound + bounds.Remaining >= bestFinish || knownCost <= lowerBound) { continue; }
                    if (!c.To.Allows(shape) || !access.Allows(c.To) && c.To.Island != source.Face.Island) { continue; }
                    RoutePoint via = new(v.Face.Region, crossingPoint, c.Gap);
                    RoutePoint landing = new(c.To.Region, c.Landing, c.ArrivalGap ?? c.Gap);
                    if (aquatic && (!Wet(via) || !Wet(landing))) continue;
                    if (shape.Crouches)
                    {
                        if (c.Gap is Gap opening && (QueryPolicy.BelowWater(via.Region,via.World) ||
                            QueryPolicy.BelowWater(landing.Region,landing.World)) &&
                            !NavigationWorld.Usable(opening,policy.GapWidth,shape with { Crouches = false },approachBlockedDoors)) { continue; }
                    }
                    if (!exits.Clear.Covers(v.Node.World,via.World) &&
                        via.Region.Blocked(v.Node.World,via.World,shape,v.Face.Mode)) { continue; }
                    // The sweep already tested its endpoint with this footprint.
                    // Leaving water can change the footprint even in the same face.
                    if ((via.Region != landing.Region || via.World != landing.World || v.Face.Mode != c.To.Mode ||
                        via.Region.Key.Hull == null || (v.Face.Mode != NavAction.Swim &&
                        QueryPolicy.BelowWater(via.Region,v.Node.World) && !QueryPolicy.BelowWater(via.Region,via.World))) &&
                        landing.Region.Blocked(landing.World,landing.World,shape,c.To.Mode)) { continue; }
                    if (via.Region.Key.Hull == null && ExteriorObstacles.SegmentBlocked(v.Face.Region.Key,v.Node.World,via.World,shape,
                        c.Gap != null ? c.To.Region.Key.Hull?.Submarine : null)) { continue; }
                    Door? blockedDoor = bounds.StackBlocker;
                    float step = policy.Step(v.Node, via,ignoreDoorAccess:blockedDoor != null);
                    float crossing = float.IsFinite(step) && via != landing
                        ? policy.Step(via, landing, v.Node,ignoreDoorAccess:blockedDoor != null) : 0;
                    if (blockedDoor == null && approachBlockedDoors && c.Gap?.ConnectedDoor is { CanBeTraversed: false } door &&
                        (!float.IsFinite(step + crossing) || !NavigationWorld.Usable(c.Gap,policy.GapWidth,shape)))
                    {
                        if (ObstacleSteering.AlreadyTried(shape.Actor,door.Item)) { continue; }
                        blockedDoor = door;
                        step = policy.Step(v.Node,via,ignoreDoorAccess:true);
                        crossing = float.IsFinite(step) && via != landing
                            ? policy.Step(via,landing,v.Node,ignoreDoorAccess:true) : 0;
                    }
                    var score = new SearchCost(v.G.Travel + step + crossing,
                        v.G.Doors + (blockedDoor == null ? 0 : Math.Max(1,bounds.Cuts)),
                        v.G.Drops + (c.Drop.HasValue ? 1 : 0));
                    if (!float.IsFinite(score.Travel) || knownCost <= score) { continue; }
                    bool stopAtDoor = false;
                    if (obstacleGoal != null && blockedDoor != null)
                    {
                        if (obstacleGoal == blockedDoor.Item || obstacleGoal == blockedDoor.LinkedGap) { continue; }
                        // Without a room guide, avoid unrelated doors leading away from the goal.
                        bool forward = buffers.Preferred.TryGetValue(v.Face.Region,out var here) &&
                            buffers.Preferred.TryGetValue(c.To.Region,out var there) && there.Index > here.Index;
                        if (!forward && Vector2.DistanceSquared(crossingPoint,end) >=
                            Vector2.DistanceSquared(source.Point,end)) { continue; }
                        stopAtDoor = true;
                    }
                    knownCost = score;
                    int next = visits.Count;
                    visits.Add(new(c.To, landing, score, current, index, blockedDoor));
                    if (stopAtDoor)
                    {
                        // During an ordinary search, leave cuts behind all open detours.
                        // The dedicated door pass already ruled those out. Rank its
                        // endpoints by distance without exploring every side room first.
                        if (approachBlockedDoors) { queue.Enqueue(next,new(score.Travel + bounds.Remaining)); }
                        else { alternatives.Enqueue(next,score + bounds.Remaining); }
                        continue;
                    }
                    var frame = c.To.Region.Key.Frame;
                    if (guided && preferCorridor)
                    {
                        if (buffers.Preferred.TryGetValue(c.To.Region,out var guide))
                        { queue.Enqueue(next,score + guide.Tail + policy.MinimumTravelCost(landing.World,guide.Exit)); }
                        else { alternatives.Enqueue(next,score + bounds.Remaining); }
                        continue;
                    }
                    bool preferred = !preferCorridor || (preferVessel
                        ? frame == home || targetFrame != home && frame != null && home!.IsConnectedTo(frame)
                        : corridor!.Contains(c.To.Region.Key));
                    var frontier = preferred ? queue : alternatives;
                    frontier.Enqueue(next, score + bounds.Remaining);
                }
                if (checkEntries && incoming!.Contains(v.Face))
                {
                    entryBound = EntryBound();
                    checkEntries = !float.IsFinite(entryBound.Travel);
                }
            }
        }
        if (!paused && !partial && direct == null && (finish < 0 || bestFinish.Doors > 0 || visits[finish].BlockedDoor != null) &&
            request is { } live && crewGoal is { } goal &&
            TryAlternateDestination(visits,dst.Region,shape,policy,goal,end,live.Visibility,
                out int alternateIndex,out var alternate,out var alternateCost))
        {
            finish = alternateIndex;
            dst = alternate;
            bestFinish = alternateCost;
        }
        if (paused)
        {
            finish = nearest;
            bestFinish = visits[finish].G;
            dst = visits[finish].Node;
            partial = true;
        }
        if (finish < 0 && budget.Exhausted) { return direct ?? NoPath(budget.Failure); }
        if (finish < 0) { return direct ?? NoPath(policy.BlockedReason ?? "No connected triangle corridor with sufficient clearance"); }
        var trail = buffers.Trail;
        Door? terminalDoor = null;
        Gap? terminalStack = null;
        for (int i = finish; i != 0; i = visits[i].Parent)
        {
            var v = visits[i];
            if (v.BlockedDoor == null) { trail.Add(i); continue; }
            if (!request.HasValue) return NoPath("A feasibility query cannot finish at a blocked door");
            // Walking backwards, the last gate seen is the first on the route.
            trail.Clear();
            terminalDoor = v.BlockedDoor;
            terminalStack = buffers.Bounds[v.Exit].StackBlocker != null ? buffers.Exits[v.Exit].Gap : null;
            finish = v.Parent;
            dst = new(visits[finish].Face.Region,buffers.Exits[v.Exit].Via);
        }
        trail.Reverse();
        var last = visits[finish];
        float finalCost = terminalDoor == null ? bestFinish.Travel : last.G.Travel + policy.Step(last.Node,dst);
        // The vanilla public Cost accumulates F along the parent chain. Consumers use
        // its scale for path-switch hysteresis; geometric length is a separate property.
        double accumulated = 0;
        foreach (int i in trail)
        {
            var v = visits[i];
            accumulated += v.G.Travel + policy.MinimumTravelCost(v.Node.World,dst.World);
        }
        var result = new SteeringPath { Cost = finalCost + (float)accumulated };
        Dictionary<WayPoint, PlatformDrop>? platformDrops = null;
        Dictionary<WayPoint, Portal>? swimPassages = null;
        if (terminalDoor != null)
        {
            platformDrops = AddVerifiedCrossings(result, src, dst, buffers, shape, out swimPassages);
            Register(result, "Alternative");
            return result;
        }
        Add(result, source.Face.Region, source.Point);
        Vector2 anchor = source.Point;
        Region region = source.Face.Region;
        var edges = buffers.FunnelEdges;
        void Flush(Vector2 p)
        {
            MeshMath.Funnel(anchor, edges, p, buffers.Corners);
            foreach (var corner in buffers.Corners) { AddSegment(result, region, corner, shape); }
            anchor = p; edges.Clear();
        }
        foreach (int i in trail)
        {
            var v = visits[i];
            var crossing = buffers.Exits[v.Exit];
            var edge = crossing.Edge;
            var parent = visits[v.Parent];
            bool usesEquipment = policy.EnvironmentAction(parent.Node,new(region,crossing.Via,crossing.Gap)).HasValue;
            if (usesEquipment) { Flush(parent.Node.World); }
            if (!usesEquipment && v.Face != parent.Face && crossing.Gap == null && !crossing.Action &&
                v.Face.Mode == parent.Face.Mode && (v.Face.Region == region ||
                v.Face.Region.Key.IsOcean && region.Key.IsOcean))
            {
                // Face vertices are CCW. Viewed from the old face, its outgoing edge runs right to left.
                Vector2 direction = v.Face.Region.ToWorld(v.Face.Center) - parent.Face.Region.ToWorld(parent.Face.Center);
                if (shape.Vessel != null)
                {
                    // A path along the exact edge of the vessel envelope makes the
                    // native helm brake against the wall. Leave steering room on
                    // long portals while retaining a passage through narrow ones.
                    float length = Vector2.Distance(edge.A,edge.B);
                    float inset = Math.Min(0.3f, (shape.Right - shape.Left) * 0.35f / Math.Max(1,length));
                    edge = new(Vector2.Lerp(edge.A,edge.B,inset),Vector2.Lerp(edge.B,edge.A,inset));
                }
                edges.Add(MeshMath.Cross(direction, edge.A - edge.Middle) >= 0 ? edge : new(edge.B, edge.A));
                continue;
            }
            Flush(crossing.Via);
            if (crossing.Gap is Gap gap)
            {
                // Keep a single actionable door node; the next node lies on the far side.
                var old = result.Nodes[^1];
                old.ConnectedGap = gap;
                // A ladder on the far deck cannot be grabbed through the breach.
                if (gap.ConnectedWall == null || !gap.IsHorizontal)
                { old.Ladders ??= v.Face.Region.LadderAt(crossing.Landing - v.Face.Region.Offset); }
            }
            region = v.Face.Region; anchor = crossing.Landing;
            AddLanding(result, crossing, shape, ref platformDrops, ref swimPassages);
            if (crossing.ArrivalGap!=null) { result.Nodes[^1].ConnectedGap=crossing.ArrivalGap; }
        }
        if (policy.EnvironmentAction(last.Node,dst).HasValue) { Flush(last.Node.World); }
        Flush(dst.World);
        if (policy.HasCallbacks || NavigationWorld.Instance.Frozen)
        {
            var previous = src;
            float simplifiedCost = 0;
            foreach (var wp in result.Nodes)
            {
                var key = PathViews.RegionOf(wp);
                var point = new RoutePoint(NavigationWorld.Instance.Geometry(key, shape), wp.WorldPosition, wp.ConnectedGap);
                simplifiedCost += policy.Step(previous, point);
                if ((previous.Region == point.Region || previous.Region.Key.IsOcean && point.Region.Key.IsOcean) &&
                    previous.Region.Blocked(previous.World,point.World,shape))
                {
                    simplifiedCost = float.PositiveInfinity;
                    break;
                }
                if (previous.Region.Key.Hull == null && point.Region.Key.Hull == null &&
                    ExteriorObstacles.SegmentBlocked(previous.Region.Key.IsShell ? previous.Region.Key :
                        point.Region.Key,previous.World,point.World,shape))
                {
                    simplifiedCost = float.PositiveInfinity;
                    break;
                }
                if (!float.IsFinite(simplifiedCost)) { break; }
                previous = point;
            }
            if (!float.IsFinite(simplifiedCost) || policy.EstimatesTravelTime && simplifiedCost > finalCost + 0.05f)
            {
                // Smoothing must keep the feasible, faster movement found by the search.
                result = new SteeringPath { Cost = result.Cost };
                platformDrops = AddVerifiedCrossings(result, src, dst, buffers, shape, out swimPassages);
            }
        }
        if (shape.Vessel != null && policy.DistanceOnly) { result = ShortenHelmRoute(result,shape); }
        Register(result,policy.EstimatesTravelTime ? "Mixed" : "Alternative");
        return result;

        void Register(SteeringPath path, string strategy)
        {
            if (paused) { strategy = "Pending"; }
            else if (partial) { strategy = "Segment"; }
            // Only the scratch sets are pooled. Each returned path retains
            // its own region sequence and door snapshot for live validation.
            foreach (int i in trail) { buffers.RouteRegions.Add(visits[i].Face.Region); }
            buffers.RouteRegions.Add(src.Region);
            foreach (var node in path.Nodes)
            {
                if (node.ConnectedGap is Gap gap) { buffers.RouteGaps.Add(gap); }
            }
            var record = new RouteRecord(shape, buffers.RouteRegions.ToArray(), buffers.RouteGaps.ToArray(),
                terminalDoor == null ? $"[{strategy}] {reason}" : $"[{strategy}] Approach door {terminalDoor.Item.ID} ({reason})",
                terminalDoor, platformDrops, swimPassages) { HasContinuation = partial, TravelCost = finalCost, BlockedStack = terminalStack };
            Routes.Add(path,record);
            if (paused)
            {
                buffers.Suspended = true;
                buffers.Snapshot(target.Face.Region);
                suspended.Add(path,new(request!.Value,source,target,start,buffers,nearest,approachBlockedDoors,
                    budget,corridor,resume?.SawHazard == true || policy.SawHazard)
                    { RetryStandingDoors = resume?.RetryStandingDoors == true });
            }
        }
    }

    // A shallow water layer can split a ladder just above a closed hatch. Native
    // steering needs the hatch as NextNode before the climber hits the lid.
    private static void TrimHatchApproach(List<WayPoint> nodes, Door hatch, in AgentShape shape,
        Dictionary<WayPoint, PlatformDrop>? drops, Dictionary<WayPoint, Portal>? swimPassages)
    {
        var gate = nodes[^1];
        if (gate.Ladders is not Ladder ladder || gate.CurrentHull is not Hull hull ||
            gate.Submarine != hatch.Item.Submarine) { return; }

        // The waypoint tracks the collider center. Include the full vertical
        // extent of a climber approaching from either deck.
        var blocked = hatch.Item.Rect;
        if (shape.Character && shape.Climb)
        {
            blocked.Y -= shape.Bottom;
            blocked.Height += shape.Top - shape.Bottom;
        }
        int first = nodes.Count - 1;
        while (first > 1)
        {
            var point = nodes[first - 1];
            var approach = nodes[first - 2];
            if (point.Ladders != ladder || approach.Ladders != ladder ||
                point.CurrentHull != hull || approach.CurrentHull != hull ||
                point.ConnectedGap != null || point.Stairs != null ||
                drops?.ContainsKey(point) == true || swimPassages?.ContainsKey(point) == true ||
                !Submarine.RectContains(blocked,point.Position,inclusive: true)) { break; }
            first--;
        }
        if (first == nodes.Count - 1) { return; }

        var before = nodes[first - 1];
        before.linkedTo.Remove(nodes[first]);
        gate.linkedTo.Remove(nodes[^2]);
        Link(before,gate);
        nodes.RemoveRange(first,nodes.Count - 1 - first);
    }

    private static void AddLanding(SteeringPath path, in Crossing crossing, in AgentShape shape,
        ref Dictionary<WayPoint, PlatformDrop>? drops, ref Dictionary<WayPoint,Portal>? swimPassages)
    {
        var room = crossing.To.Region;
        var landing = crossing.Landing;
        if (crossing.Gap?.ConnectedDoor is { IsHorizontal: true } hatch)
        {
            TrimHatchApproach(path.Nodes,hatch,shape,drops,swimPassages);
            // Native door checks infer travel direction from the next waypoint.
            // A rounded landing or the near edge of a hull inside the frame
            // can make the bot close the hatch before crossing it.
            if (shape.Character && path.Nodes[^1].Ladders != null && crossing.ArrivalGap == null &&
                !crossing.RequiresWater && crossing.Drop == null &&
                room.Key.Hull is Hull destination && destination.Submarine == hatch.Item.Submarine &&
                (Math.Abs(landing.Y - hatch.Item.WorldPosition.Y) < 1 ||
                 NavigationWorld.FillsHatch(crossing.Gap,destination)))
            {
                float center = hatch.Item.Position.Y;
                bool descending = path.Nodes[^1].CurrentHull is Hull source
                    ? source.Position.Y > destination.Position.Y : destination.Position.Y < center;
                float y = descending ? MathF.Ceiling(center) - 1 : MathF.Floor(center) + 1;
                landing.Y = hatch.Item.WorldPosition.Y + (y - center);
            }
        }
        Add(path, room, landing);
        if (crossing.RequiresWater)
        {
            (swimPassages ??= [])[path.Nodes[^1]] = new(room.ToLocal(crossing.Via),room.ToLocal(crossing.Landing));
        }
        if (crossing.Drop is { } drop) { (drops ??= [])[path.Nodes[^1]] = drop; }
    }

    private static Dictionary<WayPoint, PlatformDrop>? AddVerifiedCrossings(SteeringPath path, RoutePoint src,
        RoutePoint dst, SearchBuffers buffers, AgentShape shape, out Dictionary<WayPoint,Portal>? swimPassages)
    {
        swimPassages = null;
        Dictionary<WayPoint, PlatformDrop>? drops = null;
        Add(path, src.Region, src.World);
        foreach (int i in buffers.Trail)
        {
            var v = buffers.Visits[i];
            var crossing = buffers.Exits[v.Exit];
            AddDescent(path, buffers.Visits[v.Parent].Face.Region, crossing.Via, shape);
            if (crossing.Gap != null) { path.Nodes[^1].ConnectedGap = crossing.Gap; }
            AddLanding(path, crossing, shape, ref drops, ref swimPassages);
            if ((crossing.ArrivalGap ?? crossing.Gap) is Gap arrivalGap) { path.Nodes[^1].ConnectedGap = arrivalGap; }
        }
        AddDescent(path, dst.Region, dst.World, shape);
        return drops;
    }

    private static SteeringPath ShortenHelmRoute(SteeringPath route,AgentShape vessel)
    {
        var nodes = route.Nodes;
        if (nodes.Count < 3) { return route; }
        var result = new SteeringPath { Cost=route.Cost };
        int i = 0;
        while (true)
        {
            var at = nodes[i];
            at.linkedTo.Clear();
            if (result.Nodes.Count > 0) { Link(result.Nodes[^1], at); }
            result.AddNode(at);
            if (i == nodes.Count-1) { return result; }
            int next = i+1;
            if (PathViews.RegionOf(at).IsOcean && PathViews.RegionOf(nodes[next]).IsOcean)
            {
                while (next+1 < nodes.Count && PathViews.RegionOf(nodes[next+1]).IsOcean &&
                    NavigationWorld.Instance.SegmentFits(at.WorldPosition,nodes[next+1].WorldPosition,vessel))
                { next++; }
            }
            i = next;
        }
    }

    private static void AddSegment(SteeringPath result, Region region, Vector2 end, AgentShape shape)
    {
        Vector2 start = result.Nodes[^1].WorldPosition;
        if (region.Key.Hull != null)
        {
            int steps = (int)Math.Ceiling(Vector2.Distance(start, end) / WayPoint.LadderWaypointInterval);
            for (int i = 1; i < steps; i++)
            {
                var p = Vector2.Lerp(start, end, (float)i / steps);
                if (region.LadderAt(p - region.Offset) != null || region.StairsAt(p - region.Offset) != null)
                { Add(result, region, p); }
            }
        }
        AddDescent(result, region, end, shape);
    }

    private static void AddDescent(SteeringPath path, Region region, Vector2 end, AgentShape shape)
    {
        // Native steering can advance a node while still above it. Reserve half
        // the drop allowance for that lead, and never subdivide an unsupported fall.
        var previous = path.Nodes[^1];
        if (region.Key.Hull is Hull hull && previous.CurrentHull == hull && previous.ConnectedGap == null &&
            previous.Ladders == null && previous.Stairs == null && shape.Walk &&
            shape.Actor?.AnimController is HumanoidAnimController anim)
        {
            var start = previous.WorldPosition;
            float height = start.Y - end.Y;
            float step = ConvertUnits.ToDisplayUnits(anim.ImpactTolerance / 4);
            if (step >= 1 && height > step && height > Math.Abs(start.X-end.X) &&
                region.CoversWalkingSegment(start,end,actor:shape.Actor))
            {
                int count = (int)Math.Ceiling(height / step);
                for (int i = 1; i < count; i++) { Add(path,region,Vector2.Lerp(start,end,(float)i / count)); }
            }
        }
        Add(path,region,end);
    }

    private static void Link(WayPoint from, WayPoint to)
    {
        // Route views have a predecessor and a successor. Keep callback-only
        // views empty, and avoid List's default four slots for linked ones.
        if (from.linkedTo.Capacity == 0) { from.linkedTo.Capacity = 2; }
        if (to.linkedTo.Capacity == 0) { to.linkedTo.Capacity = 2; }
        from.linkedTo.Add(to);
        to.linkedTo.Add(from);
    }

    private static void Add(SteeringPath path, Region region, Vector2 p)
    {
        if (path.Nodes.Count > 0 && PathViews.RegionOf(path.Nodes[^1]) == region.Key && Vector2.DistanceSquared(path.Nodes[^1].WorldPosition,p) < 1) { return; }
        var view = PathViews.Create(region, p);
        if (path.Nodes.Count > 0) { Link(path.Nodes[^1], view); }
        path.AddNode(view);
    }
}
