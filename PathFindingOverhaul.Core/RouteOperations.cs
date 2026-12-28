using System.Collections.Immutable;
using System.Numerics;

namespace PathFindingOverhaul;

public readonly record struct Passage(int Node,ushort Id,Vector2 Entrance,Vector2 Exit,Vector2? WaitAt,float Distance);
public sealed record RouteValidation(bool Valid,int FirstInvalid,int SafeThrough,int SuffixStart,string? Reason,
    ushort? EntityId,long SnapshotFrame)
{
    public NavQueryStatus Status { get; init; } = NavQueryStatus.Success;
    public bool SegmentConstraintsValid { get; init; }
}
public enum RepairKind { Reused, Reconnected, FullSearch, Failed }
public sealed record RouteRepair(RepairKind Kind,NavQueryResult Result,float ReusedDistance);
public enum Reachability { Complete, WorkPoint, Unknown, Unreachable }
public sealed record RouteEstimate(Reachability Reachability,float TravelDistance,float EstimatedTime,
    int InteractionCount,RoomRisk Risk,float? WorkPointCost,bool RemainingUnknown,NavDestruction RequiredCapability,
    NavQueryStatus Status,long RoundId = 0,long SnapshotFrame = 0);

public sealed class RouteHandle : IDisposable
{
    internal sealed record Dependency(int Node,ushort Key,ushort Id,bool Open,Vector2 Center,float Size,
        bool Horizontal);
    internal sealed record Anchor(int Part, QPose Pose,RoomRisk Risk);
    internal sealed record Data(NavQueryRequest Request,ImmutableArray<NavPathNode> Nodes,
        ImmutableArray<Dependency> Gates,ImmutableArray<Anchor> Anchors,NavDestructionTarget? Obstacle,long Round);
    private Data? data;
    internal void AssignRound(long round) { if (data is { } d) data = d with { Round = round }; }
    internal Data? Read() => Volatile.Read(ref data);
    public ImmutableArray<Passage> Passages { get; }
    public ImmutableArray<NavSegmentConstraint> SegmentConstraints { get; }
    public long Id { get; } = Interlocked.Increment(ref counter);
    private static long counter;
    internal RouteHandle(Data data,ImmutableArray<Passage> passages, QuerySnapshot map)
    {
        this.data = data;
        Passages = passages;
        SegmentConstraints = RouteSegments.Build(data,map);
    }
    public void Dispose() => Interlocked.Exchange(ref data,null);

    internal static RouteHandle Capture(QuerySnapshot map,NavQueryRequest request,NavQueryResult result,
        IEnumerable<(int Node,QLink Link)> links)
    {
        var gates = ImmutableArray.CreateBuilder<Dependency>();
        var passages = ImmutableArray.CreateBuilder<Passage>();
        var anchors = ImmutableArray.CreateBuilder<Anchor>();
        var nodes = result.Path.ToImmutableArray();
        foreach (var n in nodes)
        {
            int part = map.TryFace(n.FaceId,out var f) ? f.Part : 0;
            anchors.Add(new(part,map.Poses[part],map.Risks.GetValueOrDefault(n.HullId ?? 0)));
        }
        foreach (var (index,link) in links)
        {
            int i = Math.Min(index,nodes.Length-1);
            void Track(ushort? key)
            {
                if (key is not ushort id || !map.Gates.TryGetValue(id,out var g)) return;
                gates.Add(new(i,id,g.PassageId,g.Open,g.Center,g.Size,g.Horizontal));
            }
            Track(link.Gate);
            Track(link.ArrivalGate);
            Track(link.MiddleGate);
            if (link.Gate is not ushort gate || !map.Gates.TryGetValue(gate,out var primary)) continue;
            if (primary.Stack?.Sections is { } sections)
            {
                var p = request.Profile;
                float y = nodes[i].Position.Y-primary.Center.Y;
                var size = nodes[i].Action switch
                {
                    NavAction.Swim => p.SwimSize, NavAction.Crouch => p.CrouchSize, _ => p.GroundedSize
                };
                float half = (size.Y > 0 ? size.Y : p.Height)/2;
                foreach (var s in sections)
                    if (s.Bottom < y+half && s.Top > y-half) Track(s.Gate);
            }
            var entry = primary.Center;
            var exit = link.ArrivalGate is ushort other ? map.Gates[other].Center : nodes[i].Position;
            ushort passage = link.MiddleGate ?? primary.PassageId;
            int wait = i-1;
            while (wait >= 0 && Vector2.DistanceSquared(nodes[wait].Position,entry) < 64*64) wait--;
            passages.Add(new(i,passage,entry,exit,wait >= 0 ? nodes[wait].Position : null,nodes[i].Cost));
        }
        // One reservation spans the whole climb, including intermediate landings
        // where the same ladder is selected again on the next mesh face.
        for (int i=0; i<nodes.Length; i++)
        {
            if (nodes[i].Interaction is not { Method:NavOperation.Ladder } ladder) continue;
            int last = i;
            for (int j=i+1; j<nodes.Length; j++)
            {
                if (nodes[j].Interaction is { Method:NavOperation.Ladder } next && next.ObjectId != ladder.ObjectId) break;
                if (nodes[j].Action == NavAction.Climb) last = j;
                else if ((nodes[j].Tags & NavTag.Climb) == 0) break;
            }
            int wait = i-1;
            while (wait >= 0 && Vector2.DistanceSquared(nodes[wait].Position,nodes[i].Position) < 64*64) wait--;
            passages.Add(new(last,ladder.ObjectId,nodes[i].Position,nodes[last].Position,
                wait >= 0 ? nodes[wait].Position : null,nodes[i].Cost));
            i = last;
        }
        return new(new(request,nodes,gates.ToImmutable(),anchors.ToImmutable(),result.DestructionTarget,result.RoundId),
            [..passages.OrderBy(p=>p.Distance)],map);
    }
}

public sealed partial class QuerySnapshot
{
    internal bool TryFace(long id,out QFace face)
    {
        if (Map.ById.TryGetValue(id,out int index)) { face = Map.Faces[index]; return true; }
        face = Wet.FirstOrDefault(f => f.Id == id)!;
        return face != null;
    }

    public RouteValidation ValidateRoute(RouteHandle route,int cursor,NavQueryRequest current)
    {
        var data = route.Read();
        RouteValidation Reject(string reason) => new(false,cursor,cursor-1,data?.Nodes.Length ?? 0,reason,null,Version);
        if (data == null || cursor < 0 || cursor >= data.Nodes.Length) return Reject("Invalid handle or cursor");
        if (current.Profile != data.Request.Profile || current.AllowedDestruction != data.Request.AllowedDestruction ||
            current.AllowDoorWait != data.Request.AllowDoorWait)
            return Reject("Capabilities changed");
        var check = new QueryKernel();
        if (!check.Prepare(this,current)) return Reject("Invalid profile");
        if (current.GroundedHullId is ushort deck && current.Profile.Type == NavQueryType.Humanoid &&
            Map.Rooms.ContainsKey(deck) && !RemovedRooms.Contains(deck) &&
            data.Nodes[cursor] is { HullId: ushort intended, Action: NavAction.Walk or NavAction.Stairs or NavAction.Crouch } next)
        {
            var anchor = data.Anchors[cursor];
            if (anchor.Part >= Poses.Length) return Reject("Face removed");
            var point = Poses[anchor.Part].World(anchor.Pose.Local(next.Position));
            float height = current.Profile.GroundCenterHeight > 0 ? current.Profile.GroundCenterHeight : current.Profile.Height/2;
            if (deck != intended && Math.Abs(point.Y-current.Start.Y) > height && !data.Nodes.Any(n => n.HullId == deck))
                return Reject("Off route deck");
            if (next.Action == NavAction.Stairs && check.PastLanding(data,cursor,deck))
                return Reject("Stair landing passed");
        }
        int first = -1,last = -1;
        string? reason = null;
        ushort? entity = null;
        bool constraintsValid = !route.SegmentConstraints.IsDefaultOrEmpty;
        Vector2 previous = current.Start;
        void Invalid(int i,string why,ushort? id)
        {
            if (first < 0) { first = i; reason = why; entity = id; }
            last = Math.Max(last,i);
        }
        for (int i = cursor; i < data.Nodes.Length; i++)
        {
            var n = data.Nodes[i];
            var a = data.Anchors[i];
            if (!TryFace(n.FaceId,out var face) || face.Part != a.Part || face.Hull != n.HullId || face.Sub != n.SubmarineId)
            { Invalid(i,"Face removed",n.HullId); continue; }
            if (n.DropPlatformId is ushort platform &&
                (i == 0 || RemovedItems.Contains(platform) || !TryFace(data.Nodes[i-1].FaceId,out var departure) ||
                 !departure.Links.Any(link => link.PlatformId == platform && link.Action == NavAction.Drop &&
                     Face(link.To).Id == n.FaceId)))
                Invalid(i,"Drop platform changed",platform);
            if (!route.SegmentConstraints.IsDefaultOrEmpty && route.SegmentConstraints[i] is { LadderId: ushort ladder } segment)
            {
                if (face.Ladder != ladder || !Ladders.TryGetValue(ladder,out var target) || !target.Allows(current.Profile.Species))
                    Invalid(i,"Ladder changed",ladder);
                else if (segment.Flags.HasFlag(NavSegmentFlags.PauseCandidate) &&
                    (!RouteSegments.Supports(this,data,i,ladder) || !RouteSegments.Supports(this,data,i-1,ladder)))
                    constraintsValid = false;
            }
            var pose = Poses[face.Part];
            var point = pose.World(a.Pose.Local(n.Position));
            var delta = point-n.Position;
            if (a.Pose.Cos != pose.Cos || a.Pose.Sin != pose.Sin) Invalid(i,"Rotation changed",n.SubmarineId);
            if (n.HullId is ushort hull && Risks.GetValueOrDefault(hull) is var risk &&
                (risk.Fire > a.Risk.Fire || risk.Pressure > a.Risk.Pressure || risk.Flooding > a.Risk.Flooding+.05f ||
                 risk.OxygenDeficit > a.Risk.OxygenDeficit+.05f)) Invalid(i,"Risk increased",hull);
            QGate? crossing = null;
            foreach (var d in data.Gates)
            {
                if (d.Node != i) continue;
                if (!Gates.TryGetValue(d.Key,out var g) || !g.Enabled || g.PassageId != d.Id ||
                    g.Open != d.Open || g.Size != d.Size || g.Horizontal != d.Horizontal || Vector2.DistanceSquared(g.Center,d.Center+delta) > .01f ||
                    !current.ExcludedPassages.IsDefaultOrEmpty && current.ExcludedPassages.Contains(d.Id))
                    Invalid(i,"Passage changed",d.Id);
                else crossing ??= g;
                if (n.Action == NavAction.Dock && (!Extra.Values.Any(edges => edges.Any(e =>
                    e.Action == NavAction.Dock && e.To == Map.ById.GetValueOrDefault(n.FaceId,-1) &&
                    (e.Gate == d.Key || e.ArrivalGate == d.Key || e.MiddleGate == d.Key)))))
                    Invalid(i,"Dock disconnected",d.Id);
            }
            QFace? source = null;
            if (crossing != null && i > 0 && !TryFace(data.Nodes[i-1].FaceId,out source))
                Invalid(i,"Passage approach removed",data.Nodes[i-1].HullId);
            if (!check.Segment(face,n,previous,point,source,crossing)) Invalid(i,"Posture, operation or obstruction changed",n.Interaction?.ObjectId);
            previous = point;
        }
        if (data.Obstacle == null && data.Nodes[^1].Interaction?.Method != NavOperation.WaitForDoor &&
            Vector2.DistanceSquared(previous,current.End) >
            MathF.Pow(Vector2.Distance(data.Nodes[^1].Position,data.Request.End)+.1f,2))
            Invalid(data.Nodes.Length-1,"Goal moved",null);
        int safe = first < 0 ? data.Nodes.Length-1 : first-1;
        // A closed gate can invalidate a button before its crossing.
        if (first >= 0 && entity is ushort blocked)
            for (int i = cursor; i < first; i++)
                if (data.Nodes[i].Interaction?.PassageId == blocked) { safe = i-1; break; }
        return new(first < 0,first,safe,last+1,reason,entity,Version)
            { SegmentConstraintsValid = first < 0 && constraintsValid };
    }

    public RouteRepair RepairRoute(RouteHandle route,int cursor,NavQueryRequest input,NavQueryOptions? options = null,
        CancellationToken token = default)
    {
        var validation = ValidateRoute(route,cursor,input);
        var data = route.Read();
        input = input with { Kind = NavQueryKind.FindPath, KeepRoute = true };
        // A new ladder or a safer landing may now be available. Never splice a stale drop or wait.
        if (data != null && data.Obstacle == null && data.Request.Profile == input.Profile &&
            data.Nodes[^1].Interaction?.Method != NavOperation.WaitForDoor &&
            !data.Nodes.Any(n => n.Action == NavAction.Drop) && validation.SuffixStart < data.Nodes.Length &&
            data.Anchors.All(a => a.Part < Poses.Length && a.Pose == Poses[a.Part]))
        {
            var nodes = data.Nodes;
            int join = validation.Valid ? cursor : validation.SuffixStart;
            while (join < nodes.Length && (nodes[join].Interaction != null ||
                nodes[join].Action is not (NavAction.Walk or NavAction.Swim or NavAction.Steer) ||
                data.Gates.Any(d => d.Node == join))) join++;
            if (join < nodes.Length-1)
            {
                var prefix = Query(input with { End = nodes[join].Position, Radius = 0, AllowedDestruction = 0, AllowDoorWait = false },options,token);
                if (prefix.Success && !prefix.Path.Any(n => n.Action == NavAction.Drop) && prefix.Route?.Read() is { } head && head.Nodes[^1].FaceId == nodes[join].FaceId &&
                    head.Nodes[^1].Action == nodes[join].Action)
                {
                    int offset = head.Nodes.Length-1-join;
                    float reused = nodes[^1].Cost-nodes[join].Cost;
                    var merged = head.Nodes.AddRange(nodes.Skip(join+1).Select(n =>
                        n with { Cost = prefix.Cost+n.Cost-nodes[join].Cost }));
                    var combined = new RouteHandle(head with { Request = input, Nodes = merged, Round = data.Round,
                        Anchors = head.Anchors.AddRange(data.Anchors.Skip(join+1)),
                        Gates = head.Gates.AddRange(data.Gates.Where(d => d.Node > join).Select(d => d with { Node = d.Node+offset })) },
                        prefix.Route.Passages.AddRange(route.Passages.Where(p => p.Node > join)
                            .Select(p => p with { Node = p.Node+offset, Distance = merged[p.Node+offset].Cost })),this);
                    if (ValidateRoute(combined,0,input).Valid)
                    {
                        prefix.Route.Dispose();
                        return new(validation.Valid ? RepairKind.Reused : RepairKind.Reconnected,
                            prefix with { Route = combined, Path = merged, Point = merged[^1].Position, Cost = merged[^1].Cost },reused);
                    }
                    combined.Dispose();
                }
                prefix.Route?.Dispose();
                if (prefix.Status is NavQueryStatus.BudgetExceeded or NavQueryStatus.Cancelled)
                    return new(RepairKind.Failed,prefix,0);
            }
        }
        var full = Query(input,options,token);
        return new(full.Success ? RepairKind.FullSearch : RepairKind.Failed,full,0);
    }

    public RouteEstimate Estimate(NavQueryRequest input,NavQueryOptions? options = null,CancellationToken token = default)
    {
        var result = Query(input with { Kind = NavQueryKind.FindPath, KeepRoute = false },options,token);
        float seconds = 0, cost = 0;
        int operations = 0;
        RoomRisk risk = default;
        foreach (var node in result.Path)
        {
            seconds += (node.Cost-cost)/(node.Action switch
            { NavAction.Climb => 60, NavAction.Crouch => 70, NavAction.Swim => 100, _ => 150 });
            cost = node.Cost;
            if (node.Interaction != null) operations++;
            if (node.HullId is ushort room && Risks.TryGetValue(room,out var r))
                risk = new(Math.Max(risk.Fire,r.Fire),Math.Max(risk.Pressure,r.Pressure),
                    Math.Max(risk.Flooding,r.Flooding),Math.Max(risk.OxygenDeficit,r.OxygenDeficit));
        }
        if (result.RequiresDoorWait)
            return new(Reachability.Unknown,result.Cost,float.PositiveInfinity,operations,risk,null,true,0,result.Status);
        return new(result.IsPartial ? Reachability.WorkPoint : result.Success ? Reachability.Complete :
            result.Status == NavQueryStatus.Unreachable ? Reachability.Unreachable : Reachability.Unknown,
            result.Cost,result.Success ? seconds+operations*.5f : float.PositiveInfinity,operations,risk,
            result.IsPartial ? result.Cost : null,result.IsPartial,result.DestructionTarget?.Kind ?? 0,result.Status);
    }
}

internal sealed partial class QueryKernel
{
    // The snapshot has no live stair fixtures. Require a supported outgoing
    // walk beyond the last tread and requery instead of skipping any nodes.
    internal bool PastLanding(RouteHandle.Data data,int cursor,ushort deck)
    {
        const float band = 12;
        var nodes = data.Nodes;
        var first = nodes[cursor];
        Vector2 Position(int i)
        {
            var a = data.Anchors[i];
            return world.Poses[a.Part].World(a.Pose.Local(nodes[i].Position));
        }
        var start = request.Start;
        if (Position(cursor).Y < start.Y-band) return false;
        bool onDeck = false;
        for (int i = cursor; i < nodes.Length; i++)
        {
            var n = nodes[i];
            if (n.SubmarineId != first.SubmarineId || n.HullId != first.HullId && n.HullId != deck ||
                data.Anchors[i].Part >= world.Poses.Length || n.Interaction != null ||
                (n.Tags & (NavTag.Platform | NavTag.Swim | NavTag.Climb)) != 0) return false;
            if (!onDeck && n.Action == NavAction.Stairs) continue;
            if (n.Action != NavAction.Walk || n.HullId != deck) return false;
            var exit = Position(i-1);
            var end = Position(i);
            if (Math.Abs(end.Y-start.Y) > band) return false;
            if (Math.Abs(exit.Y-end.Y) <= band && (start.X-exit.X)*(end.X-start.X) > 0)
                return Supported(deck,start,end,NavAction.Walk);
            // A zero-length portal emits only the receiving walk node at the turn.
            if (onDeck) return false;
            onDeck = true;
        }
        return false;
    }

    internal bool Prepare(QuerySnapshot map,NavQueryRequest input)
    {
        world = map;
        request = input;
        options = new();
        profile = input.Profile;
        return Valid();
    }

    internal bool Segment(QFace face,NavPathNode node,Vector2 start,Vector2 point,QFace? source,QGate? crossing)
    {
        if (!Visible(face) || Mode(face,point,node.Action == NavAction.Crouch) is not { } mode) return false;
        if (node.Action is NavAction.Climb or NavAction.Swim or NavAction.Walk or NavAction.Stairs or NavAction.Crouch or NavAction.Steer &&
            node.Action != mode) return false;
        if (node.Interaction is { } op)
        {
            if (op.Method == NavOperation.Ladder)
            {
                if (face.Ladder != op.ObjectId || !world.Ladders.TryGetValue(op.ObjectId,out var ladder) ||
                    !CanOperate(ladder,point,face)) return false;
            }
            else if (op.Method == NavOperation.WaitForDoor)
            {
                if (!request.AllowDoorWait || Excluded(op.PassageId) ||
                    !world.Gates.Values.Any(g => g.PassageId == op.PassageId && g.Enabled && !g.Open &&
                        g.Controls.Length == 0 && g.Door.Allows(profile.Species))) return false;
            }
            else if (!world.Gates.Values.Any(g => g.PassageId == op.PassageId && g.Enabled && !g.Open &&
                !Excluded(g.PassageId) && g.Controls.Any(t => t.Id == op.ObjectId && t.Method == op.Method &&
                CanOperate(t,point,face,mode)))) return false;
        }
        if (source != null && source.Sea != face.Sea && crossing is { } gate)
        {
            if (Mode(source,start) is not { } from) return false;
            return ExteriorPassage(source,face,start,point,Box(from),gate,gate.Stack != null) &&
                Clear(face,point,point,Box(mode));
        }
        return Clear(face,start,point,Box(mode));
    }
}
