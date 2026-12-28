using System.Numerics;

namespace PathFindingOverhaul;

internal sealed partial class QueryKernel
{
    private readonly record struct Step(Location At, NavAction Action, NavInteraction? Operation = null,
        ushort? PlatformId = null, bool Forced = false);
    private readonly record struct Visit(Location At, int Previous, float Cost, int First, int Count, long Entry);
    // Store accepted transitions contiguously. The worker reuses this buffer across searches.
    private readonly Dictionary<int,QLink> crossed = [];
    private readonly List<(int Node,QLink Link)> crossings = [];
    private readonly List<Step> transitions = [];
    private readonly List<Visit> visits = [];
    private readonly Dictionary<(int,NavAction,long),int> best = [];
    private readonly PriorityQueue<int,(float,int)> frontier = new();
    private readonly List<int> reverse = [];
    private readonly List<Step> steps = [];
    private readonly List<(float Start,float End)> coverage = [];

    private void ClearSearch()
    {
        crossed.Clear();
        crossings.Clear();
        waitVisit = doorVisit = -1;
        breakingDoors = false;
        best.Clear();
        frontier.Clear();
        visits.Clear();
        transitions.Clear();
        steps.Clear();
        path.Clear();
        reverse.Clear();
        considered.Clear();
    }

    private void Append(Step step)
    {
        var at = step.At;
        var f = world.Face(at.Face);
        float cost = 0;
        if (path.Count > 0)
        {
            var last = path[^1];
            if (last.Position == at.Point && last.Action == step.Action && step.Operation == null &&
                last.FaceId == f.Id) { return; }
            cost = last.Cost+Vector2.Distance(last.Position,at.Point);
        }
        path.Add(new(at.Point,f.Id,Tags(f,at.Point),step.Action,f.Sub,f.Hull,step.Operation,cost)
            { DropPlatformId = step.PlatformId, ForcedDrop = step.Forced });
    }

    private void AppendVisits(int index)
    {
        for (int v = index; v > 0; v = visits[v].Previous) { reverse.Add(v); }
        for (int i = reverse.Count-1; i >= 0; i--)
        {
            var visit = visits[reverse[i]];
            for (int j = 0; j < visit.Count; j++) { Append(transitions[visit.First+j]); }
            // Append can coalesce points. Map every crossing to the emitted cursor.
            if (request.KeepRoute && crossed.TryGetValue(reverse[i],out var link))
                crossings.Add((path.Count-1,link));
        }
    }

    private enum DropPass { None, Ordinary, Forced }
    private DropPass allowedDrops, deferredDrops;
    private int waitVisit;
    private float waitScore;

    private async ValueTask<bool> Route(Location from,Location to,bool straight,bool collectDoors = false)
    {
        // Retries share the same snapshot, expansion counter, time limit and slice handle.
        allowedDrops = straight ? DropPass.Forced : DropPass.None;
        do
        {
            deferredDrops = DropPass.None;
            if (await RoutePass(from,to,straight,collectDoors).ConfigureAwait(false)) return true;
            allowedDrops = deferredDrops;
        } while (allowedDrops != DropPass.None);
        return false;
    }

    private async ValueTask<bool> RoutePass(Location from,Location to,bool straight,bool collectDoors)
    {
        ClearSearch();
        breakingDoors = collectDoors;
        var source = world.Face(from.Face);
        var target = world.Face(to.Face);
        NavInteraction? ladder = null;
        if (from.Mode == NavAction.Climb && source.Ladder is ushort id)
        { ladder = new(NavOperation.Ladder,from.Point,id,id); }
        Append(new(from,from.Mode,ladder));
        if (source.Sea && target.Sea && from.Mode == to.Mode && from.Mode is NavAction.Swim or NavAction.Steer)
        {
            if (Clear(source,from.Point,to.Point,Box(from.Mode))) { Append(new(to,to.Mode)); return true; }
            if (straight) { return false; }
            if (await SeaRoute(from,to).ConfigureAwait(false)) { return true; }
            reverse.Clear();
            steps.Clear();
        }
        visits.Add(new(from,-1,0,0,0,-1));
        frontier.Enqueue(0,(0,0));
        while (frontier.TryDequeue(out int index,out _))
        {
            await Expand().ConfigureAwait(false);
            var current = visits[index];
            var at = current.At;
            if (Best(at,current.Entry) != index) { continue; }
            var face = world.Face(at.Face);
            var lowGoal = to.Point + Rise(target,NavAction.Crouch) - Rise(target,to.Mode);
            bool standAtGoal = !straight && at.Face == to.Face && at.Mode == NavAction.Crouch &&
                to.Mode is NavAction.Walk or NavAction.Stairs && Clear(face,at.Point,lowGoal,Box(at.Mode)) &&
                Clear(face,lowGoal,to.Point,Box(at.Mode));
            if (standAtGoal || at.Face == to.Face && at.Mode == to.Mode && Clear(face,at.Point,to.Point,Box(at.Mode)) ||
                at.Mode == to.Mode && face.Sea && target.Sea && at.Mode == NavAction.Swim &&
                Clear(face,at.Point,to.Point,Box(at.Mode)))
            {
                AppendVisits(index);
                if (standAtGoal) { Append(new(new(to.Face,lowGoal,at.Mode),at.Mode)); }
                Append(new(to,to.Mode));
                Smooth();
                return true;
            }
            // Each directed portal has a stable ordinal within this immutable snapshot.
            // Revisiting it with a slightly different floating-point intercept is not a new state.
            long entry = (long)at.Face << 32;
            foreach (var e in face.Links) { await Explore(index,current,e,entry++,from,to,straight).ConfigureAwait(false); }
            if (world.Extra.TryGetValue(at.Face,out var extra))
            { foreach (var e in extra) { await Explore(index,current,e,entry++,from,to,straight).ConfigureAwait(false); } }
            if (profile.CanCrouch && !Vessel && !straight &&
                Mode(face,at.Point,at.Mode != NavAction.Crouch) is { } other && other != at.Mode)
            {
                var p = Closest(face,at.Point,other);
                if (Clear(face,at.Point,p,Box(NavAction.Crouch)) && Clear(face,p,p,Box(other)))
                {
                    steps.Clear();
                    steps.Add(new(new(at.Face,p,other),other));
                    Enqueue(index,current,to,current.Entry);
                }
            }
        }
        return false;
    }

    private void Smooth()
    {
        int n = 1, nextCrossing = 0;
        for (int i = 1; i < path.Count; i++)
        {
            var next = path[i];
            while (n >= 2 && (nextCrossing == 0 || crossings[nextCrossing-1].Node < n-1))
            {
                var prev = path[n-1];
                var a = path[n-2];
                if (prev.Interaction != null || a.Action != prev.Action || prev.Action != next.Action ||
                    prev.HullId != a.HullId || prev.HullId != next.HullId || prev.Action is not
                    (NavAction.Steer or NavAction.Swim or NavAction.Walk or NavAction.Crouch)) { break; }
                if (prev.HullId is ushort room)
                {
                    if (!Supported(room,a.Position,next.Position,prev.Action)) { break; }
                }
                else if (prev.Action is NavAction.Walk or NavAction.Crouch || !world.Face(visits[0].At.Face).Sea ||
                    !Clear(world.Face(visits[0].At.Face),a.Position,next.Position,Box(prev.Action))) { break; }
                n--;
            }
            if (nextCrossing < crossings.Count && crossings[nextCrossing].Node == i)
            {
                crossings[nextCrossing] = (n,crossings[nextCrossing].Link);
                nextCrossing++;
            }
            path[n] = next with { Cost = path[n-1].Cost + Vector2.Distance(path[n-1].Position,next.Position) };
            n++;
        }
        path.RemoveRange(n,path.Count-n);
        for (int i = 1; i < path.Count; i++)
        {
            var node = path[i];
            var previous = path[i-1];
            if (node.Action != NavAction.Walk || node.HullId == null || node.HullId != previous.HullId ||
                previous.Action != NavAction.Walk) { continue; }
            var delta = node.Position-previous.Position;
            if (Math.Abs(delta.Y) > Math.Max(24,Math.Abs(delta.X)))
            { path[i] = node with { Action = delta.Y > 0 ? NavAction.Ascend : NavAction.Drop }; }
        }
    }

    private bool Forced(QLink edge,Location at)
    {
        var face = world.Face(at.Face);
        var dest = world.Face(edge.To);
        float height = Span(face,edge,at.Mode).Middle.Y -
            (edge.World ? edge.Landing.Y : world.Poses[dest.Part].World(edge.Landing).Y + Rise(face,at.Mode).Y);
        float? limit = (dest.Tags & (NavTag.Platform | NavTag.Floor)) == NavTag.Platform
            ? profile.MaxSafePlatformDrop ?? profile.MaxSafeDrop : profile.MaxSafeDrop;
        return height > limit;
    }

    private ValueTask Explore(int index,Visit current,QLink edge,long entry,Location from,Location to,bool straight)
    {
        if (!Visible(world.Face(edge.To))) return default;
        if (edge.Action == NavAction.Drop)
        {
            var required = Forced(edge,current.At) ? DropPass.Forced : DropPass.Ordinary;
            if (required == DropPass.Forced && !profile.AllowForcedDrops) return default;
            if (required > allowedDrops)
            {
                if (deferredDrops == DropPass.None || required < deferredDrops) deferredDrops = required;
                return default;
            }
        }
        var crossing = Cross(current.At,edge,from.Point,to.Point,straight);
        if (!crossing.IsCompletedSuccessfully) return ResumeCross(crossing,index,current,edge,entry,to);
        if (crossing.Result) AcceptCross(index,current,edge,entry,to);
        return default;
    }

    private async ValueTask ResumeCross(ValueTask<bool> crossing,int index,Visit current,QLink edge,long entry,Location to)
    {
        if (await crossing.ConfigureAwait(false)) AcceptCross(index,current,edge,entry,to);
    }

    private void AcceptCross(int index,Visit current,QLink edge,long entry,Location to)
    {
        int before = visits.Count;
        Enqueue(index,current,to,entry);
        if (request.KeepRoute && before < visits.Count && (edge.Gate != null || edge.Action != null))
            crossed[before] = edge;
    }

    // Small searches avoid hashing a point for every relaxation. Preserve the same
    // (face, posture, incoming portal) labels when switching to the indexed frontier.
    private const int SmallFrontier = 8;
    private int Best(Location at,long entry)
    {
        if (visits.Count > SmallFrontier && best.TryGetValue((at.Face,at.Mode,entry),out int found))
            return found;
        for (int i = Math.Min(visits.Count,SmallFrontier)-1; i >= 0; i--)
        {
            var visit = visits[i];
            if (visit.Entry != entry || visit.At.Mode != at.Mode || visit.At.Face != at.Face) continue;
            if (i == 0 || transitions[visit.First+visit.Count-1] is not
                ({ Action: NavAction.BreakDoor } or { Operation.Method: NavOperation.WaitForDoor })) return i;
        }
        return -1;
    }

    private void Enqueue(int index,Visit current,Location to,long entry)
    {
        float cost = current.Cost;
        Vector2 p = current.At.Point;
        foreach (var step in steps) { cost += Vector2.Distance(p,step.At.Point); p = step.At.Point; }
        var at = steps[^1].At;
        // Terminal approaches compete separately. Never put a hypothetical
        // landing in the frontier or supersede an ordinary route to this face.
        if (steps[^1].Operation?.Method == NavOperation.WaitForDoor)
        {
            float score = cost + Vector2.Distance(p,to.Point);
            if (waitVisit >= 0 && score >= waitScore) return;
            waitScore = score;
            waitVisit = visits.Count;
        }
        else if (steps[^1].Action == NavAction.BreakDoor)
        {
            float score = cost+Vector2.Distance(p,to.Point);
            if (doorVisit >= 0 && score >= doorScore) { return; }
            doorScore = score;
            doorVisit = visits.Count;
        }
        else
        {
            int old = Best(at,entry);
            if (old >= 0 && visits[old].Cost <= cost+0.001f) { return; }
            if (visits.Count >= SmallFrontier)
                best[(at.Face,at.Mode,entry)] = visits.Count;
            frontier.Enqueue(visits.Count,(cost+Vector2.Distance(p,to.Point),visits.Count));
        }
        visits.Add(new(at,index,cost,transitions.Count,steps.Count,entry));
        transitions.AddRange(steps);
    }

    private QPortal Span(QFace face,QLink edge,NavAction mode)
    {
        if (edge.World) { return edge.Span; }
        var pose = world.Poses[face.Part];
        return new QPortal(pose.World(edge.Span.A),pose.World(edge.Span.B)).Offset(Rise(face,mode));
    }

    private static bool OnLine(QPortal span,Vector2 from,Vector2 to,out Vector2 p)
    {
        if (span.TryIntersect(from,to,out p)) { return true; }
        p = QueryGeometry.Closest(from,to,span.A);
        if (Vector2.DistanceSquared(span.A,p) <= 0.01f) { return true; }
        p = QueryGeometry.Closest(from,to,span.B);
        if (Vector2.DistanceSquared(span.B,p) <= 0.01f) { return true; }
        p = QueryGeometry.Closest(span.A,span.B,from);
        if (Vector2.DistanceSquared(from,p) <= 0.01f) { return true; }
        p = QueryGeometry.Closest(span.A,span.B,to);
        return Vector2.DistanceSquared(to,p) <= 0.01f;
    }

    private NavInteraction? operation;
    private NavAction action;
    private NavInteraction lastOperation;
    private ValueTask<bool> Cross(Location at,QLink edge,Vector2 start,Vector2 goal,bool straight)
    {
        steps.Clear();
        operation = null;
        action = edge.Action ?? at.Mode;
        var face = world.Face(at.Face);
        var dest = world.Face(edge.To);
        var span = Span(face,edge,at.Mode);
        var delta = edge.World ? edge.Landing-edge.Span.Middle :
            world.Poses[dest.Part].World(edge.Landing)-world.Poses[face.Part].World(edge.Span.Middle);
        var box = Box(at.Mode);
        if (edge.Action == NavAction.Drop && (delta.Y >= 0 || edge.PlatformId is ushort platform && world.RemovedItems.Contains(platform) || at.Mode is not (NavAction.Walk or NavAction.Crouch) ||
            Forced(edge,at) && !profile.AllowForcedDrops)) return new(false);
        QGate? door = null, arrivalDoor = null;
        QStack? stack = null;
        float stackCenter = 0;
        if (edge.Gate is ushort key)
        {
            if (!world.Gates.TryGetValue(key,out var gate) || !gate.Enabled ||
                Excluded(gate.PassageId)) { return new(false); }
            gate = Clearance(gate,false);
            var original = span;
            if (!Clip(ref span,gate,box) || straight && !OnLine(span,at.Point,goal,out _))
            {
                if (!profile.CanInteract || edge.ArrivalGate != null || gate.Stack is not { } planned) { return new(false); }
                span = original;
                if (!Clip(ref span,Clearance(gate,true),box))
                { return new(false); }
                stack = planned;
                stackCenter = gate.Center.Y;
            }
            if (edge.Action == NavAction.Drop && gate.Door.Id != 0) return new(false);
            if (!gate.Open) { door = gate; }
            if (edge.ArrivalGate is ushort other)
            {
                var peer = span.Offset(delta);
                if (!world.Gates.TryGetValue(other,out var remote) || !remote.Enabled ||
                    Excluded(remote.PassageId) || !Clip(ref peer,Clearance(remote,false),box)) { return new(false); }
                span = peer.Offset(-delta);
                if (!remote.Open) { arrivalDoor = remote; }
            }
        }
        if (edge.MiddleGate is ushort middle)
        {
            if (!world.Gates.TryGetValue(middle,out var opening) || !opening.Enabled || !opening.Open ||
                Excluded(opening.PassageId) || !Clip(ref span,opening,box)) return new(false);
        }
        Vector2 via = span.Middle;
        if (straight)
        {
            if (!OnLine(span,at.Point,goal,out via) ||
                Vector2.DistanceSquared(via+delta,QueryGeometry.Closest(via,goal,via+delta)) > 0.01f) { return new(false); }
        }
        else if (OnLine(span,at.Point,goal,out var hit)) { via = hit; }
        var land = via+delta;
        if (Mode(dest,land,at.Mode == NavAction.Crouch) is not { } mode)
        {
            if (at.Mode != NavAction.Crouch || Mode(dest,land) is not { } fallback) { return new(false); }
            mode = fallback;
        }
        if (edge.Action == NavAction.Drop && mode == NavAction.Swim && Forced(edge,at)) return new(false);
        bool shaft = at.Mode == NavAction.Drop || mode == NavAction.Drop;
        if (shaft && (face.Sub != dest.Sub || face.Hull == null || dest.Hull == null ||
            edge.Action == NavAction.Dock || face.Hull != dest.Hull && edge.Gate == null ||
            edge.Gate is ushort hatch &&
            world.Gates[hatch] is not { Horizontal:false, Open:true, Door.Id: > 0 })) return new(false);
        var otherBox = Box(mode);
        bool Connected(Vector2 p)
        {
            var q = p+delta;
            if (shaft && (p.Y > at.Point.Y+.01f || q.Y > p.Y+.01f)) return false;
            if (Mode(dest,q,mode == NavAction.Crouch) != mode || !Clear(face,at.Point,p,box) || !Clear(dest,q,q,otherBox)) { return false; }
            if (p == q) { return true; } // Both endpoint checks above already cover a zero-length seam.
            if (face.Sea != dest.Sea && edge.Gate is ushort gateId)
                return ExteriorPassage(face,dest,p,q,box,world.Gates[gateId],stack != null);
            return Clear(face,p,q,box) && Clear(dest,p,q,otherBox);
        }
        if (!Connected(via))
        {
            if (straight || span.A == span.B) { return new(false); }
            bool valid = false;
            for (int i = 0; i <= 12; i++)
            {
                var p = Vector2.Lerp(span.A,span.B,i/12f);
                if (Connected(p)) { via = p; land = p+delta; valid = true; break; }
            }
            if (!valid) { return new(false); }
        }
        if (arrivalDoor == null && stack == null)
        {
            if (door is not { } single) return new(FinishCross(at,edge,via,land,mode,null));
            var pending = Operate(at,single,via,start,straight);
            if (!pending.IsCompletedSuccessfully)
                return ResumeDoor(pending,at,edge,via,land,mode,single);
            return new(CompleteDoor(pending.Result,at,single,via) && FinishCross(at,edge,via,land,mode,null));
        }
        return OperateCross(at,edge,start,straight,via,land,mode,door,arrivalDoor,stack,stackCenter);
    }

    private async ValueTask<bool> ResumeDoor(ValueTask<bool> pending,Location at,QLink edge,
        Vector2 via,Vector2 land,NavAction mode,QGate gate) =>
        CompleteDoor(await pending.ConfigureAwait(false),at,gate,via) && FinishCross(at,edge,via,land,mode,null);

    private bool CompleteDoor(bool reached,Location at,QGate gate,Vector2 via)
    {
        if (!reached) return DoorApproach(at,gate,via);
        operation = lastOperation;
        if (steps.Count == 0)
            steps.Add(new(at with { Point = lastOperation.Position },NavAction.Door,lastOperation));
        return true;
    }

    private async ValueTask<bool> OperateCross(Location at,QLink edge,Vector2 start,bool straight,
        Vector2 via,Vector2 land,NavAction mode,QGate? door,QGate? arrivalDoor,QStack? stack,float stackCenter)
    {
        // Prefer the passage side of the receiving hatch. With the departure
        // hatch open, a short passage or a wired button can require operating
        // the receiving hatch from the source room before entering the dock.
        NavInteraction? afterExit = null;
        if (arrivalDoor is { } arrival)
        {
            if (await Operate(new(edge.To,via,mode),arrival,land,via,true,inPassage:true).ConfigureAwait(false))
            { afterExit = lastOperation; }
            else if (door == null) { door = arrival; }
            else { return false; }
        }
        if (stack != null)
        {
            if (!await OperateStack(at,door,stack,via.Y-stackCenter,via,start,straight).ConfigureAwait(false)) { return false; }
        }
        else if (door is { } closed)
        {
            if (!CompleteDoor(await Operate(at,closed,via,start,straight).ConfigureAwait(false),at,closed,via))
                return false;
        }
        return FinishCross(at,edge,via,land,mode,afterExit);
    }

    private bool FinishCross(Location at,QLink edge,Vector2 via,Vector2 land,NavAction mode,NavInteraction? afterExit)
    {
        var face = world.Face(at.Face);
        var dest = world.Face(edge.To);
        if (steps.Count > 0 && (steps[^1].Action == NavAction.BreakDoor ||
            steps[^1].Operation?.Method == NavOperation.WaitForDoor)) { return true; }
        if (land != via) { steps.Add(new(at with { Point = via },at.Mode)); }
        if (afterExit is { } peerOp)
        {
            operation ??= peerOp;
            steps.Add(new(new(edge.To,peerOp.Position,mode),NavAction.Door,peerOp));
        }
        if (mode == NavAction.Climb && (at.Mode != mode || face.Ladder != dest.Ladder))
        {
            if (dest.Ladder is not ushort id || !world.Ladders.TryGetValue(id,out var ladder) ||
                !CanOperate(ladder,land,dest)) { return false; }
            var climb = new NavInteraction(NavOperation.Ladder,land,id,id);
            operation ??= climb;
            steps.Add(new(new(edge.To,land,mode),mode,climb));
        }
        action = edge.Action ?? (land.Y > via.Y+32 && mode == NavAction.Swim ? NavAction.Ascend : mode);
        steps.Add(new(new(edge.To,land,mode),action,PlatformId:edge.PlatformId,
            Forced:edge.Action == NavAction.Drop && Forced(edge,at)));
        return true;
    }

    // The room's exterior shell covers its open doors too. Ignore only that
    // shell on the gated span, retaining real walls, terrain and other vessels.
    private bool ExteriorPassage(QFace source,QFace target,Vector2 start,Vector2 end,
        NavBounds box,QGate gate,bool planned)
    {
        var room = source.Sea ? target : source;
        var sea = source.Sea ? source : target;
        var delta = end-start;
        float travel = gate.Horizontal ? delta.X : delta.Y;
        float distance = gate.Horizontal ? gate.Center.X-start.X : gate.Center.Y-start.Y;
        var at = Math.Abs(travel) < .001f ? end : start + delta*Math.Clamp(distance/travel,0,1);
        var opening = new QPortal(at,at);
        if (!Clip(ref opening,Clearance(gate,planned),box) || !Clear(room,start,end,box)) return false;
        // Flood triangles are world-space and can have Part == 0 even on a vessel.
        int owner = -1;
        if (room.Sub is ushort id)
        {
            for (int i = 0; i < world.Map.Parts.Length; i++)
                if (world.Map.Parts[i].Owner == id) { owner = i; break; }
        }
        return !Hit(sea,start,end,box,out _,out _,owner);
    }

    private QGate Clearance(QGate gate,bool planned)
    {
        if (gate.Stack is not { } stack) return gate;
        if (stack.Sections == null)
            return planned ? gate with { ExtraBelow = stack.Below, ExtraAbove = stack.Above } : gate;
        float half = gate.Size/2, lo = -half, hi = half;
        bool changed;
        do
        {
            changed = false;
            foreach (var part in stack.Sections)
            {
                if (part.Bottom > hi || part.Top < lo || !world.Gates.TryGetValue(part.Gate,out var neighbor) ||
                    !neighbor.Enabled || Excluded(neighbor.PassageId) || (!planned && !neighbor.Open)) continue;
                if (part.Bottom < lo) { lo = part.Bottom; changed = true; }
                if (part.Top > hi) { hi = part.Top; changed = true; }
            }
        } while (changed);
        return gate with { ExtraBelow = (int)(-half-lo), ExtraAbove = (int)(hi-half) };
    }

    private static bool Clip(ref QPortal span,QGate gate,NavBounds box)
    {
        float half = gate.Size/2;
        var axis = gate.Horizontal ? Vector2.UnitY : Vector2.UnitX;
        float center = Vector2.Dot(axis,gate.Center);
        float lo = center-half-Vector2.Dot(axis,box.Low), hi = center+half-Vector2.Dot(axis,box.High);
        if (gate.ExtraBelow > 0) { lo = Math.Max(center-half,lo-gate.ExtraBelow); }
        if (gate.ExtraAbove > 0) { hi = Math.Min(center+half,hi+gate.ExtraAbove); }
        if (hi <= lo) { return false; }
        float a = Vector2.Dot(axis,span.A), b = Vector2.Dot(axis,span.B);
        if (Math.Abs(b-a) < 0.001f) { return a >= lo && a <= hi; }
        float x = (lo-a)/(b-a), y = (hi-a)/(b-a);
        float left = Math.Max(0,Math.Min(x,y)), right = Math.Min(1,Math.Max(x,y));
        if (left > right) { return false; }
        span = new(Vector2.Lerp(span.A,span.B,left),Vector2.Lerp(span.A,span.B,right));
        return true;
    }
}
