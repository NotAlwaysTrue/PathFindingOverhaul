using System.Numerics;

namespace PathFindingOverhaul;

internal sealed partial class QueryKernel
{
    private async ValueTask<bool> OperateStack(Location at,QGate? primary,QStack stack,float y,Vector2 via,Vector2 start,
        bool straight)
    {
        operation = null;
        var box = Box(at.Mode);
        Step? cut = null;
        if (primary is { } door && !await Add(door).ConfigureAwait(false)) { return false; }
        foreach (var leaf in stack.Leaves)
        {
            if (y+box.Bottom >= leaf.Bottom && y+box.Top <= leaf.Top) { continue; }
            if (!world.Gates.TryGetValue(leaf.Gate,out var gate) || !gate.Enabled ||
                Excluded(gate.PassageId) || !await Add(gate).ConfigureAwait(false)) { return false; }
        }
        // The returned path ends at the first cut. Keep all normal controls ahead
        // of it regardless of the order in which the hull enumerated its gaps.
        if (cut is { } work)
        {
            if (steps.Count > 0 && steps[^1].At != at) { steps.Add(new(at,at.Mode)); }
            steps.Add(work);
        }
        if (straight)
        {
            // Every operation was checked on this line. Visit them in travel order.
            for (int i = 1; i < steps.Count; i++)
            {
                for (int j = i; j > 0 && Vector2.DistanceSquared(at.Point,steps[j].At.Point) <
                    Vector2.DistanceSquared(at.Point,steps[j-1].At.Point); j--)
                { (steps[j],steps[j-1]) = (steps[j-1],steps[j]); }
            }
        }
        foreach (var step in steps)
        { if (step.Operation != null) { operation = step.Operation; return true; } }
        return false;

        async ValueTask<bool> Add(QGate gate)
        {
            // Each independent approach starts at the same verified location.
            // SideTrip already retraces its own approach.
            int previous = steps.Count;
            if (!straight && previous > 0 && steps[^1].At != at) { steps.Add(new(at,at.Mode)); }
            int begin = steps.Count;
            if (!await Operate(at,gate,via,start,straight).ConfigureAwait(false))
            {
                if (!DoorApproach(at,gate,via)) { return false; }
                cut ??= steps[^1];
                steps.RemoveRange(previous,steps.Count-previous);
                return true;
            }
            var op = lastOperation;
            for (int i = 0; i < previous; i++)
            {
                if (steps[i].Operation?.ObjectId != op.ObjectId) { continue; }
                // One directly wired button can open multiple leaves. Never toggle it twice.
                steps.RemoveRange(previous,steps.Count-previous);
                return true;
            }
            if (steps.Count == begin) { steps.Add(new(at with { Point = op.Position },NavAction.Door,op)); }
            return true;
        }
    }

    private bool CanOperate(QTarget t,Vector2 point,QFace face,NavAction mode = NavAction.Climb)
    {
        var posture = Box(mode);
        if (!profile.CanInteract || !t.Allows(profile.Species) || !(profile.InteractionRange > 0)) { return false; }
        if (t.RequiredPosition is Vector2 required && Vector2.DistanceSquared(required,point) > 16*16) { return false; }
        var target = Vector2.Clamp(point,t.Position-t.HalfSize,t.Position+t.HalfSize);
        bool inside = false;
        if (t.Triggers != null)
        {
            foreach (var trigger in t.Triggers)
            {
                if (point.X >= trigger.Left && point.X <= trigger.Right &&
                    point.Y+posture.Top >= trigger.Bottom && point.Y+posture.Bottom <= trigger.Top)
                { inside = true; break; }
            }
            if (!inside && t.RequireTrigger) { return false; }
        }
        if (!inside && t.Range <= 0) { return false; }
        float range = inside ? profile.InteractionRange : Math.Min(profile.InteractionRange,t.Range);
        return Vector2.DistanceSquared(point,target) <= range*range &&
            (inside || t.ThroughWalls || Clear(face,point,target,default));
    }

    private Vector2 ApproachNormal(Location at,QGate gate,bool inPassage)
    {
        var face = world.Face(at.Face);
        var normal = gate.Horizontal ? Vector2.UnitX : Vector2.UnitY;
        float side = Vector2.Dot(normal,world.Poses[face.Part].World(face.Center)-gate.Center);
        if (inPassage || Math.Abs(side) < 0.1f || face.Sea) { side = Vector2.Dot(normal,at.Point-gate.Center); }
        return inPassage && Math.Abs(side) < 0.1f ? Vector2.Zero : normal*Math.Sign(side);
    }

    // The nearest point on the face can be too close to a closed door, while
    // stepping straight back from the portal can leave a sloping triangle.
    // Intersect the face with the clearance line and stay as close to the
    // control as possible along the resulting segment.
    private Vector2? FaceAtInset(QFace face,NavAction mode,Vector2 normal,Vector2 line,Vector2 target)
    {
        var pose = world.Poses[face.Part];
        var rise = Rise(face,mode);
        var a = pose.World(face.A)+rise;
        var b = pose.World(face.B)+rise;
        var c = pose.World(face.C)+rise;
        float da = Vector2.Dot(a-line,normal);
        float db = Vector2.Dot(b-line,normal);
        float dc = Vector2.Dot(c-line,normal);
        if (da < 0 && db < 0 && dc < 0 || da >= 0 && db >= 0 && dc >= 0) return null;

        // Put the lone vertex on one side of the line at A. Both incident
        // edges then cross the line, possibly at the same vertex.
        if ((da < 0) == (db < 0)) { (a,c) = (c,a); (da,dc) = (dc,da); }
        else if ((da < 0) == (dc < 0)) { (a,b) = (b,a); (da,db) = (db,da); }
        var first = a+(b-a)*(da/(da-db));
        var last = a+(c-a)*(da/(da-dc));
        return QueryGeometry.Closest(first,last,target);
    }

    private ValueTask<bool> Operate(Location at,QGate gate,Vector2 via,Vector2 start,bool straight,
        bool inPassage = false)
    {
        lastOperation = default;
        if (!profile.CanInteract || !gate.Door.Allows(profile.Species)) { return new(false); }
        var face = world.Face(at.Face);
        var normal = ApproachNormal(at,gate,inPassage);
        if (inPassage && normal == Vector2.Zero) { return new(false); }
        var box = Box(at.Mode);
        float inset = Math.Max(0,-Vector2.Dot(normal,normal.X+normal.Y > 0 ? box.Low : box.High));
        float bestDistance = float.PositiveInfinity;
        foreach (var t in gate.Controls)
        {
            if (!(t.Method switch
            {
                NavOperation.Manual => profile.CanOpenDoors,
                NavOperation.Button => profile.CanUseButtons,
                NavOperation.Controller => profile.CanUseControllers,
                _ => false
            }) || !t.Allows(profile.Species)) { continue; }
            if (t.Method != NavOperation.Manual && Vector2.Dot(normal,t.Position-gate.Center) < -0.01f) { continue; }
            var target = t.RequiredPosition ?? t.Position;
            var near = via + normal*Math.Max(0,inset-Vector2.Dot(via-gate.Center,normal));
            var online = QueryGeometry.Closest(straight ? start : at.Point,via,target);
            for (int i = 0; i < (straight ? 3 : 6); i++)
            {
                var candidate = i switch
                {
                    0 => online, 1 => near, 2 => at.Point, 3 => Closest(face,target,at.Mode), 4 => target,
                    _ when !float.IsFinite(bestDistance) => FaceAtInset(face,at.Mode,normal,gate.Center+normal*inset,target),
                    _ => null
                };
                if (candidate is not { } p || Vector2.Dot(normal,p-gate.Center) < inset-0.1f ||
                    straight && Vector2.DistanceSquared(p,QueryGeometry.Closest(start,via,p)) > 0.01f ||
                    (!inPassage && Mode(face,p,at.Mode == NavAction.Crouch) != at.Mode) || !CanOperate(t,p,face,at.Mode)) { continue; }
                float dist = Vector2.Distance(at.Point,p)+Vector2.Distance(p,via);
                if (dist >= bestDistance) { continue; }
                // Cross already checked the entire docking segment against both
                // vessels. Its temporary hull has no baked floor in the peer room.
                if (!inPassage && Vector2.DistanceSquared(Closest(face,p,at.Mode),p) > 0.01f)
                {
                    if (face.Hull is not ushort room || !Supported(room,at.Point,p,at.Mode) ||
                        !Supported(room,p,via,at.Mode)) { continue; }
                }
                if (!Clear(face,at.Point,p,box) || !Clear(face,p,via,box)) { continue; }
                lastOperation = new(t.Method,p,t.Id,gate.Door.Id);
                // The first point lies on the travel segment for an ordinary approach.
                // No other interaction can improve its straight-line cost.
                if (i == 0 && !straight) return new(true);
                bestDistance = dist;
            }
        }
        if (float.IsFinite(bestDistance)) { return new(true); }
        if (straight || face.Hull == null || at.Mode == NavAction.Climb) { return new(false); }
        return SideTrip(at,gate,normal,inset);
    }

    // A button can be around a corner. Search only reversible, ungated
    // passages in the approach room, then retrace them after the operation.
    private readonly Queue<int> detours = [];
    private readonly Dictionary<int,(Location At,int Previous)> approaches = [];
    private readonly List<Step> returnLeg = [];

    private async ValueTask<bool> SideTrip(Location at,QGate gate,Vector2 normal,float inset)
    {
        lastOperation = default;
        detours.Clear();
        approaches.Clear();
        returnLeg.Clear();
        var face = world.Face(at.Face);
        var box = Box(at.Mode);
        bool OnSide(Vector2 p) => Vector2.Dot(normal,p-gate.Center) >= inset-0.1f;
        foreach (var t in gate.Controls)
        {
            if (!t.Allows(profile.Species) || t.Method is not (NavOperation.Button or NavOperation.Controller) ||
                !(t.Method == NavOperation.Button ? profile.CanUseButtons : profile.CanUseControllers) ||
                Vector2.Dot(normal,t.Position-gate.Center) < -0.01f) { continue; }
            approaches.Clear();
            detours.Enqueue(at.Face);
            approaches.Add(at.Face,(at,-1));
            while (detours.TryDequeue(out int i))
            {
                await Expand().ConfigureAwait(false);
                var here = approaches[i].At;
                var f = world.Face(i);
                var p = Closest(f,t.RequiredPosition ?? t.Position,at.Mode);
                if (OnSide(p) && Mode(f,p,at.Mode == NavAction.Crouch) == at.Mode && CanOperate(t,p,f,at.Mode) && Clear(f,here.Point,p,box))
                {
                    for (int j = i; j >= 0; j = approaches[j].Previous)
                    { returnLeg.Add(new(approaches[j].At,at.Mode)); }
                    for (int j = returnLeg.Count-2; j >= 0; j--) { steps.Add(returnLeg[j]); }
                    lastOperation = new(t.Method,p,t.Id,gate.Door.Id);
                    steps.Add(new(here with { Point = p },NavAction.Door,lastOperation));
                    steps.AddRange(returnLeg);
                    return true;
                }
                foreach (var edge in f.Links)
                {
                    var other = world.Face(edge.To);
                    if (approaches.ContainsKey(edge.To) || other.Hull != face.Hull || edge.Gate != null ||
                        edge.Action != null || !Visible(other)) { continue; }
                    var q = Span(f,edge,at.Mode).Middle;
                    if (!OnSide(q) || Mode(other,q,at.Mode == NavAction.Crouch) != at.Mode ||
                        !Clear(f,here.Point,q,box) || !Clear(other,q,q,box)) { continue; }
                    approaches.Add(edge.To,(new(edge.To,q,at.Mode),i));
                    detours.Enqueue(edge.To);
                }
            }
        }
        return false;
    }

    // A shortcut must be supported over its entire length by the same posture.
    private bool Supported(ushort room,Vector2 a,Vector2 b,NavAction mode)
    {
        if (!world.Map.Rooms.TryGetValue(room,out var indices) || indices.Count == 0) { return false; }
        if (!Clear(world.Face(indices[0]),a,b,Box(mode))) { return false; }
        coverage.Clear();
        foreach (int i in indices)
        {
            var f = world.Face(i);
            var shift = Rise(f,mode);
            var pose = world.Poses[f.Part];
            if (!Interval(f,pose.Local(a-shift),pose.Local(b-shift),out var span)) { continue; }
            if (Mode(f,Vector2.Lerp(a,b,span.Start),mode == NavAction.Crouch) == mode &&
                Mode(f,Vector2.Lerp(a,b,span.End),mode == NavAction.Crouch) == mode)
            { coverage.Add(span); }
        }
        if (mode == NavAction.Swim)
        {
            foreach (var f in world.Wet)
            { if (f.Hull == room && Visible(f) && Interval(f,a,b,out var span) &&
                Mode(f,Vector2.Lerp(a,b,span.Start)) == mode && Mode(f,Vector2.Lerp(a,b,span.End)) == mode) { coverage.Add(span); } }
        }
        return QueryGeometry.CoversSegment(coverage);
    }

    private static bool Interval(QFace f,Vector2 p,Vector2 q,out (float Start,float End) span)
    {
        float lo = 0, hi = 1;
        bool Edge(Vector2 a,Vector2 b)
        {
            float d = QueryGeometry.Cross(b-a,p-a), speed = QueryGeometry.Cross(b-a,q-p);
            if (Math.Abs(speed) < 0.00001f) { return d >= -0.01f; }
            if (speed > 0) { lo = Math.Max(lo,-d/speed); }
            else { hi = Math.Min(hi,-d/speed); }
            return lo <= hi;
        }
        bool covered = Edge(f.A,f.B) && Edge(f.B,f.C) && Edge(f.C,f.A);
        span = (lo,hi);
        return covered;
    }

    private async ValueTask<NavQueryResult> Mesh(NavQueryResult result)
    {
        world.Nearby(request.Start,request.Radius+256,nearby);
        var output = new List<NavMeshFace>();
        foreach (int i in nearby)
        {
            await Expand().ConfigureAwait(false);
            var f = world.Face(i);
            if (!Visible(f)) { continue; }
            var pose = world.Poses[f.Part];
            var center = pose.World(f.Center);
            var mode = Mode(f,center);
            var rise = Rise(f,mode ?? NavAction.Walk);
            if (Vector2.DistanceSquared(request.Start,Closest(f,request.Start,mode ?? NavAction.Walk)) >
                request.Radius*request.Radius) { continue; }
            if (output.Count == request.MaxFaces) { return result with { Expansions = expanded, Faces = output.ToArray(), Truncated = true }; }
            center += rise;
            bool valid = mode != null && Clear(f,center,center,Box(mode.Value));
            if (!valid && Mode(f,center,true) is { } low)
            {
                mode = low;
                center = pose.World(f.Center)+(rise = Rise(f,low));
                valid = Clear(f,center,center,Box(low));
            }
            if (mode == NavAction.Climb) { valid &= CanOperate(world.Ladders[f.Ladder!.Value],center,f); }
            var edges = new List<NavMeshEdge>();
            async ValueTask Add(QLink e)
            {
                var other = world.Face(e.To);
                if (!Visible(other)) { return; }
                var span = Span(f,e,mode ?? NavAction.Walk);
                action = e.Action ?? mode ?? NavAction.Walk;
                bool pass = valid && await Cross(new(i,center,mode!.Value),e,center,span.Middle,false).ConfigureAwait(false);
                edges.Add(new(other.Id,span.A,span.B,pass,action,pass ? operation : null,world.Passage(e.Gate))
                { ArrivalPassageId = world.Passage(e.ArrivalGate) });
            }
            foreach (var edge in f.Links) { await Add(edge).ConfigureAwait(false); }
            if (world.Extra.TryGetValue(i,out var extra)) { foreach (var edge in extra) { await Add(edge).ConfigureAwait(false); } }
            output.Add(new(f.Id,pose.World(f.A)+rise,pose.World(f.B)+rise,pose.World(f.C)+rise,
                Tags(f,center),f.Sub,f.Hull,valid,edges.ToArray()));
        }
        return result with { Expansions = expanded, Faces = output.ToArray() };
    }
}
