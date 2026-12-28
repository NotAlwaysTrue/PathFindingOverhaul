using System.Diagnostics;
using System.Numerics;

namespace PathFindingOverhaul;

internal sealed partial class QueryKernel
{
    private QuerySnapshot world = null!;
    private NavQueryProfile profile;
    private NavQueryRequest request;
    private NavQueryOptions options = null!;
    private long started;
    private CancellationToken token, stopping;
    private int expanded, layer;
    private NavBounds ship;
    private ushort[]? exclude;
    private bool Excluded(ushort id) => !request.ExcludedPassages.IsDefaultOrEmpty && request.ExcludedPassages.Contains(id);
    private bool Vessel => profile.Type == NavQueryType.Vessel;
    private readonly HashSet<int> nearby = [], solids = [];
    private readonly List<NavPathNode> path = [];
    private readonly record struct Location(int Face, Vector2 Point, NavAction Mode);
    // The worker resets this tiny ring at every chunk boundary. A chunk belongs to
    // one immutable snapshot. Only endpoint projections are reusable, never routes.
    private struct Projection
    {
        internal NavQueryRequest Key;
        internal Location From, To;
    }
    private Projection[]? projections;
    private int count, next;
    internal void BeginChunk()
    {
        projections ??= new Projection[4];
        count = next = 0;
    }
    internal void EndChunk()
    {
        Array.Clear(projections!,0,count);
        count = next = 0;
    }

    private bool Endpoints(float radius, out Location from, out Location to)
    {
        var key = request with { RequestId = 0 };
        if (projections != null && !Vessel)
        {
            for (int i = 0; i < count; i++)
            {
                ref var slot = ref projections[i];
                if (slot.Key.Start != key.Start || slot.Key.End != key.End || slot.Key != key) continue;
                from = slot.From;
                to = slot.To;
                return true;
            }
        }
        to = default;
        if (!Project(request.Start,radius,out from) || !Project(request.End,radius,out to)) return false;
        if (projections != null && !Vessel)
        {
            projections[next] = new() { Key = key, From = from, To = to };
            next = (next + 1) % projections.Length;
            count = Math.Min(count + 1, projections.Length);
        }
        return true;
    }

    private sealed class Abort(NavQueryStatus status) : Exception
    {
        internal readonly NavQueryStatus Status = status;
    }

    internal NavQueryResult Run(QuerySnapshot snapshot, NavQueryRequest input, NavQueryOptions limits, long start,
        CancellationToken cancellation, CancellationToken shutdown, long round, long frame)
        => Solve(snapshot,input,limits,start,cancellation,shutdown,round,frame).GetAwaiter().GetResult();

    internal SearchHandle? Slices;
    internal int Expanded => expanded;
    internal long StateBytes => 8192L + visits.Capacity*48L + transitions.Capacity*64L +
        best.EnsureCapacity(0)*48L + frontier.EnsureCapacity(0)*24L + approaches.EnsureCapacity(0)*48L +
        corners.Capacity*32L + path.Capacity*80L + steps.Capacity*64L + nearby.EnsureCapacity(0)*16L +
        solids.EnsureCapacity(0)*16L + coverage.Capacity*8L + reverse.Capacity*4L + returnLeg.Capacity*64L;

    private ValueTask Expand()
    {
        Check();
        if (options.MaxExpansions > 0 && expanded >= options.MaxExpansions)
            throw new Abort(NavQueryStatus.BudgetExceeded);
        if (Slices != null && Slices.Pause(expanded,out var pending)) return pending;
        expanded++;
        return default;
    }
    internal void ResumeExpansion() { Check(); expanded++; }

    internal async ValueTask<NavQueryResult> Solve(QuerySnapshot snapshot, NavQueryRequest input, NavQueryOptions limits,
        long start,CancellationToken cancellation,CancellationToken shutdown,long round,long frame)
    {
        world = snapshot;
        profile = input.Profile;
        request = input;
        options = limits;
        started = start;
        token = cancellation;
        stopping = shutdown;
        expanded = layer = 0;
        exclude = null;
        NavQueryResult Result(NavQueryStatus s) => new(s,round,frame,frame) { Expansions = expanded, RequestId = input.RequestId };
        try
        {
            Check();
            if (!Valid()) { return Result(NavQueryStatus.InvalidInput); }
            if (input.Kind == NavQueryKind.QueryLocalMesh) { return await Mesh(Result(NavQueryStatus.Success)).ConfigureAwait(false); }
            bool straight = input.Kind == NavQueryKind.CanTraverse;
            float range = straight ? 0.05f : input.Radius;
            if (input.Kind == NavQueryKind.ProjectPoint)
            {
                if (!Project(input.Start,range,out var point)) return Result(NavQueryStatus.NoProjection);
                return new(NavQueryStatus.Success,round,frame,frame) { RequestId = input.RequestId, Expansions = expanded, Point = point.Point, Cost = Vector2.Distance(input.Start,point.Point) };
            }
            if (!Endpoints(range,out var from,out var to)) { return Result(NavQueryStatus.NoProjection); }
            NavDestructionTarget? obstacle = null;
            if (!await Route(from,to,straight,profile.CanInteract && Allows(NavDestruction.Door)).ConfigureAwait(false))
            {
                if (layer != 0)
                {
                    layer = 0;
                    if (!Project(input.Start,range,out from) || !Project(input.End,range,out to) || !await Route(from,to,straight).ConfigureAwait(false))
                    { return Result(NavQueryStatus.Unreachable); }
                }
                else if (waitVisit >= 0)
                {
                    AppendVisits(waitVisit);
                    Smooth();
                }
                else if (input.AllowedDestruction == NavDestruction.None || (obstacle = await DestructiveApproach(from,to).ConfigureAwait(false)) == null)
                { return Result(NavQueryStatus.Unreachable); }
            }
            Check();
            var result = new NavQueryResult(NavQueryStatus.Success,round,frame,frame)
            {
                Expansions = expanded, RequestId = input.RequestId, Cost = path[^1].Cost, Point = path[^1].Position, DestructionTarget = obstacle,
                Path = input.Kind == NavQueryKind.FindPath ? path.ToArray() : Array.Empty<NavPathNode>()
            };
            if (input.KeepRoute && input.Kind == NavQueryKind.FindPath)
                result.Route = RouteHandle.Capture(world,input,result,crossings);
            return result;
        }
        catch (Abort abort) { return Result(abort.Status); }
        finally
        {
            world = null!;
            exclude = null;
            token = stopping = default;
            ClearSearch();
        }
    }

    private void Check()
    {
        if (stopping.IsCancellationRequested) { throw new Abort(NavQueryStatus.RoundEnded); }
        if (token.IsCancellationRequested) { throw new Abort(NavQueryStatus.Cancelled); }
        if (options.Timeout > TimeSpan.Zero && Stopwatch.GetElapsedTime(started) >= options.Timeout)
        { throw new Abort(NavQueryStatus.BudgetExceeded); }
    }

    private bool Valid()
    {
        static bool Size(Vector2 v) => v.X > 0 && v.Y > 0 && v.LengthSquared() < 1e12f;
        static bool Limit(float? height) => height == null || (height >= 0 && float.IsFinite(height.Value));
        if (!Limit(profile.MaxSafeDrop) || !Limit(profile.MaxSafePlatformDrop) ||
            profile.CanDescendShaft && (profile.Type != NavQueryType.Creature || !profile.CanWalk) ||
            request.AllowDoorWait && (request.Kind != NavQueryKind.FindPath || profile.Type != NavQueryType.Humanoid) ||
            !Enum.IsDefined(request.Kind) || !Enum.IsDefined(profile.Type) ||
            !Enum.IsDefined(options.Mode) || options.MaxExpansions < 0 || options.Timeout < TimeSpan.Zero ||
            request.AllowedDestruction != NavDestruction.None && (request.Kind != NavQueryKind.FindPath ||
                profile.Type != NavQueryType.Humanoid || (request.AllowedDestruction & ~NavDestruction.All) != 0) ||
            !(request.Start.LengthSquared() < 1e16f && request.End.LengthSquared() < 1e16f &&
              request.Radius >= 0 && request.Radius <= 1e7f && request.MaxFaces > 0)) { return false; }
        if (Vessel)
        {
            if (!(profile.SafetyMargin >= 0 && profile.SafetyMargin < 1e6f)) { return false; }
            ship = profile.DockedBounds ?? profile.Bounds;
            if (profile.VesselId is ushort id)
            {
                if (!world.Vessels.TryGetValue(id,out var actual)) { return false; }
                ship = actual.Bounds;
                exclude = actual.Connected;
            }
            if (!ship.Valid) { return false; }
            ship = ship.Expand(profile.SafetyMargin);
            layer = world.Map.Layers.GetValueOrDefault(ship);
            return true;
        }
        return Size(new(profile.Width,profile.Height)) && (profile.SwimSize == default || Size(profile.SwimSize)) &&
            (profile.GroundedSize == default || Size(profile.GroundedSize)) &&
            (!profile.CanCrouch || Size(profile.CrouchSize)) &&
            profile.GroundCenterHeight >= 0 && profile.CrouchCenterHeight >= 0 && profile.InteractionRange >= 0 &&
            profile.GroundCenterHeight + profile.CrouchCenterHeight + profile.InteractionRange < 1e6f;
    }

    private NavBounds Box(NavAction action)
    {
        if (Vessel) { return ship; }
        var size = action switch
        {
            NavAction.Crouch => profile.CrouchSize,
            NavAction.Swim => profile.SwimSize,
            _ => profile.GroundedSize
        };
        return NavBounds.Centered(size == default ? new(profile.Width,profile.Height) : size);
    }

    private bool Visible(QFace f) => f.Layer == layer && (!Vessel || f.Sea && f.Part == 0) &&
        !world.Inactive.Contains(f.Part) && (f.Hull == null || !world.RemovedRooms.Contains(f.Hull.Value)) &&
        // Temporary flood triangles have world coordinates even on a moving vessel.
        // Their coordinate frame is not the owner of their collision geometry.
        (f.Part != 0 || f.Sub == null || world.Inactive.Count == 0 || ActiveOwner(f.Sub.Value));

    private bool ActiveOwner(ushort vessel)
    {
        foreach (int part in world.Inactive)
            if (world.Map.Parts[part].Owner == vessel) return false;
        return true;
    }

    private NavTag Tags(QFace f,Vector2 point)
    {
        if (f.Hull is not ushort room) { return f.Tags; }
        var tags = world.Water.TryGetValue(room,out float y) && point.Y <= y
            ? f.Tags | NavTag.Swim : f.Tags & ~NavTag.Swim;
        if (f.Floor == null) { return tags; }
        foreach (var (first,second) in f.Floor)
        {
            if (world.Floors[first].Blocks(profile.Species) &&
                (second < 0 || world.Floors[second].Blocks(profile.Species))) { return tags; }
        }
        return tags & ~(NavTag.Walk | NavTag.Floor | NavTag.Stairs);
    }

    private NavAction? Mode(QFace f,Vector2 point,bool crouch = false)
    {
        if (Vessel) { return NavAction.Steer; }
        var tags = Tags(f,point);
        if (crouch) { return profile.CanCrouch && profile.CanWalk && tags.HasFlag(NavTag.Walk) ? NavAction.Crouch : null; }
        if (profile.CanSwim && tags.HasFlag(NavTag.Swim)) { return NavAction.Swim; }
        if (profile.CanWalk && tags.HasFlag(NavTag.Walk))
        { return tags.HasFlag(NavTag.Stairs) ? NavAction.Stairs : NavAction.Walk; }
        if (tags.HasFlag(NavTag.Climb) && profile.CanInteract && profile.CanClimb &&
            f.Ladder is ushort id && world.Ladders.TryGetValue(id,out var target) && target.Allows(profile.Species))
        { return NavAction.Climb; }
        if (profile.CanDescendShaft && tags.HasFlag(NavTag.Climb) && f.Ladder != null)
            return NavAction.Drop;
        return null;
    }

    private Vector2 Rise(QFace f,NavAction mode)
    {
        if (mode is not (NavAction.Walk or NavAction.Crouch or NavAction.Stairs) || f.Elevation == 0) { return default; }
        float height = mode == NavAction.Crouch ? profile.CrouchCenterHeight : profile.GroundCenterHeight;
        if (mode == NavAction.Crouch && height == 0)
        { height = Math.Max(profile.CrouchSize.Y/2, (profile.GroundCenterHeight > 0 ? profile.GroundCenterHeight : f.Elevation)
            - (profile.Height-profile.CrouchSize.Y)/2); }
        return height == 0 ? default : Vector2.UnitY*(height-f.Elevation);
    }

    private Vector2 Closest(QFace f,Vector2 point,NavAction mode)
    {
        var pose = world.Poses[f.Part];
        var rise = Rise(f,mode);
        var local = pose.Local(point-rise);
        var closest = f.Closest(local);
        // A rotation round trip can turn exact containment into a nonzero projection.
        return closest == local ? point : pose.World(closest)+rise;
    }

    // At equal distance prefer rooms, then OpenWaterKey's shell order, then open sea.
    private static int ProjectionOrder(QFace face) => !face.Sea ? 0 : face.Part == 0 ? int.MaxValue : face.Part;

    private bool Project(Vector2 point,float radius,out Location result)
    {
        world.Nearby(point,radius+Math.Max(256,profile.GroundCenterHeight),nearby);
        result = default;
        float best = radius*radius;
        int bestOrder = int.MaxValue;
        bool found = false;
        foreach (int i in nearby)
        {
            Check();
            var f = world.Face(i);
            if (!Visible(f)) { continue; }
            int order = ProjectionOrder(f);
            if (found && best == 0 && order >= bestOrder) { continue; }
            var at = Closest(f,point,NavAction.Swim);
            for (int k = 0; k < (profile.CanCrouch && !Vessel ? 2 : 1); k++)
            {
                if (Mode(f,at,k == 1) is not { } mode || mode == NavAction.Drop) { continue; }
                var p = mode == NavAction.Swim ? at : Closest(f,point,mode);
                float d = Vector2.DistanceSquared(point,p);
                if (d > best) { continue; }
                if (!Clear(f,p,p,Box(mode)))
                {
                    if (best == 0 || !ProjectClear(f,point,mode,ref p)) { continue; }
                    d = Vector2.DistanceSquared(point,p);
                    if (d > best) { continue; }
                }
                if (found && d == best && (order > bestOrder ||
                    order == bestOrder && f.Id >= world.Face(result.Face).Id)) { continue; }
                if (p != at && Mode(f,p,k == 1) != mode) { continue; }
                if (mode == NavAction.Climb && !CanOperate(world.Ladders[f.Ladder!.Value],p,f)) { continue; }
                best = d;
                bestOrder = order;
                result = new(i,p,mode);
                found = true;
                if (d == 0 && (Vessel || !f.Sea)) { return true; }
            }
        }
        return found;
    }

    private bool ProjectClear(QFace f,Vector2 goal,NavAction mode,ref Vector2 point)
    {
        var box = Box(mode);
        var origin = point;
        float best = float.PositiveInfinity;
        foreach (var direction in directions)
        {
            float step = 1;
            while (step < request.Radius*2+2)
            {
                var q = Closest(f,origin+step*direction,mode);
                if (Mode(f,q,mode == NavAction.Crouch) == mode && Clear(f,q,q,box))
                {
                    float lo = 0, hi = step;
                    for (int n = 0; n < 14; n++)
                    {
                        float mid = (lo+hi)*0.5f;
                        var p = Closest(f,origin+mid*direction,mode);
                        if (Mode(f,p,mode == NavAction.Crouch) == mode && Clear(f,p,p,box)) { hi = mid; q = p; }
                        else { lo = mid; }
                    }
                    float d = Vector2.DistanceSquared(q,goal);
                    if (d < best) { best = d; point = q; }
                    break;
                }
                step *= 2;
            }
        }
        return float.IsFinite(best);
    }

    private static readonly Vector2[] directions = [Vector2.UnitX,-Vector2.UnitX,Vector2.UnitY,-Vector2.UnitY,
        new(1,1),new(-1,1),new(1,-1),new(-1,-1)];

    private bool Clear(QFace face,Vector2 a,Vector2 b,NavBounds box) =>
        !face.Sea && face.Id >= 0 && face.Ramps == null && world.Interior[face.Part].Solids.Count == 0 ||
        !Hit(face,a,b,box,out _,out _);

    private bool Blocks(QSolid solid) => !(solid.Item is ushort item && world.RemovedItems.Contains(item)) &&
        (solid.Selective is not ushort key || !world.Switches.TryGetValue(key,out var filter) || filter.Blocks(profile.Species));

    private bool Hit(QFace face,Vector2 a,Vector2 b,NavBounds box,out QSolid? obstacle,out QPose transform,
        int skipPart = -1)
    {
        obstacle = null;
        transform = default;
        if (face.Sea && (Math.Min(a.Y,b.Y)+box.Bottom < world.Bottom || Math.Max(a.Y,b.Y)+box.Top > world.Top)) { return true; }
        bool capsule = false;
        if (face.Ramps != null && (face.Tags & NavTag.Walk) != 0 &&
            (Tags(face,a) & NavTag.Swim) == 0 && (Tags(face,b) & NavTag.Swim) == 0)
        {
            capsule = profile.Type == NavQueryType.Humanoid && box.Right <= box.Top;
            if (!capsule)
            {
                var pose = world.Poses[face.Part];
                foreach (var ramp in face.Ramps)
                {
                    if (QueryGeometry.SweepBounds(ramp.Extension,pose.Local(a),pose.Local(b),default,out _,0.01f))
                    { return true; }
                }
            }
        }
        int first = face.Sea || face.Id < 0 ? 0 : face.Part;
        int end = face.Sea || face.Id < 0 ? world.Map.Parts.Length : first+1;
        for (int i = first; i < end; i++)
        {
            var part = face.Sea ? world.Map.Parts[i] : world.Interior[i];
            if (i == skipPart || world.Inactive.Contains(i) || part.Solids.Count == 0 ||
                exclude != null && part.Owner is ushort id && Array.IndexOf(exclude,id) >= 0) { continue; }
            var pose = world.Poses[i];
            bool rotated = pose.Sin != 0 || pose.Cos != 1;
            var low = Vector2.Min(a,b)+box.Low;
            var high = Vector2.Max(a,b)+box.High;
            var lo = pose.Local(low);
            var hi = pose.Local(high);
            if (rotated)
            {
                var center = pose.Local((low+high)/2);
                var pad = new Vector2(Vector2.Distance(low,high)/2);
                lo = center-pad; hi = center+pad;
            }
            solids.Clear();
            part.Obstacles.Collect(lo,hi,solids);
            foreach (int j in solids)
            {
                var solid = part.Solids[j];
                if (solid.Outside != face.Sea || solid.Max.X < lo.X || solid.Max.Y < lo.Y ||
                    solid.Min.X > hi.X || solid.Min.Y > hi.Y) { continue; }
                if (!Blocks(solid)) { continue; }
                if (rotated)
                {
                    var points = Array.ConvertAll(solid.Points,pose.World);
                    if (!QueryGeometry.SweepBounds(points,a,b,box,out _,0.01f)) { continue; }
                }
                else if (capsule
                    ? !QueryGeometry.SweepCapsule(solid.Points,a-pose.Origin,b-pose.Origin,box,out _)
                    : !QueryGeometry.SweepBounds(solid.Points,a-pose.Origin,b-pose.Origin,box,out _,0.01f)) { continue; }
                obstacle = solid;
                transform = pose;
                return true;
            }
        }
        return false;
    }
}
