using Barotrauma;
using Clipper2Lib;
using FarseerPhysics;
using FarseerPhysics.Collision;
using FarseerPhysics.Collision.Shapes;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;
using Voronoi2;

namespace PathFindingOverhaul;

// Store collision outlines in the vessel's physics frame. Surfacing or towing a sub
// only changes the transform used to look up intersecting buckets.
internal sealed class ExteriorObstacles
{
    private static readonly Dictionary<Submarine, ExteriorObstacles> cache = new();
    private static ExteriorObstacles[] mobile = [];
    private static readonly HashSet<Submarine> fixedScenes = new();
    private readonly Dictionary<(int, int), List<(Vector2[] Points, bool Platform)>> buckets = new();
    private Vector2 min = new(float.PositiveInfinity), max = new(float.NegativeInfinity);
    private readonly Submarine sub;

    private ExteriorObstacles(Submarine vessel)
    {
        sub = vessel;
        foreach (var hull in Hull.HullList)
        {
            if (hull.Submarine != vessel) { continue; }
            var r = hull.Rect;
            Index([new(r.X, r.Y), new(r.Right, r.Y), new(r.Right, r.Y - r.Height), new(r.X, r.Y - r.Height)]);
        }
        foreach (var wall in Structure.WallList)
        {
            if (wall.Submarine != vessel) { continue; }
            var rect = wall.Rect;
            min = Vector2.Min(min,new(rect.Left,rect.Y-rect.Height));
            max = Vector2.Max(max,new(rect.Right,rect.Y));
            if (!wall.HasBody) { continue; }
            foreach (var (body,polygon) in MeshMath.SolidPolygons(wall))
            { Index(MeshMath.WorldVertices(body,polygon),wall.IsPlatform); }
        }
    }

    private static int Bucket(float p) => (int)Math.Floor(p / RegionKey.TileSize);
    private void Index(Vector2[] vertices, bool platform = false)
    {
        if (vertices.Length < 3) { return; }
        var lo = vertices[0]; var hi = lo;
        foreach (var p in vertices) { lo = Vector2.Min(lo,p); hi = Vector2.Max(hi,p); }
        min = Vector2.Min(min,lo); max = Vector2.Max(max,hi);
        int left = Bucket(lo.X), right = Bucket(hi.X), bottom = Bucket(lo.Y), top = Bucket(hi.Y);
        for (int x = left; x <= right; x++)
            for (int y = bottom; y <= top; y++)
            {
                if (!buckets.TryGetValue((x, y), out var list)) { buckets[(x, y)] = list = []; }
                list.Add((vertices,platform));
            }
    }

    internal static void Clear() { cache.Clear(); mobile = []; fixedScenes.Clear(); }
    internal static void PrepareMobile()
    {
        var moving = new List<ExteriorObstacles>();
        foreach (var sub in Submarine.Loaded)
        {
            if (!cache.TryGetValue(sub,out var outline)) { cache[sub] = outline = new(sub); }
            if (sub.Info.Type != SubmarineType.Player && sub.PhysicsBody?.BodyType == BodyType.Static)
            { fixedScenes.Add(sub); }
            else { moving.Add(outline); }
        }
        mobile = moving.ToArray();
    }
    internal static bool IsFixedScene(Submarine? sub) => sub != null && fixedScenes.Contains(sub);

    internal const int ShellMargin = 384;
    internal static Paths64 Shell(Submarine sub,AgentShape shape,Region region,out Paths64 physical)
    {
        if (!cache.TryGetValue(sub,out var outline)) { cache[sub] = outline = new(sub); }
        var rect=sub.Borders;
        var center=sub.WorldPosition-sub.Position;
        int margin=ShellMargin+(int)Math.Max(shape.High.Length(),shape.Low.Length());
        var domain=new Paths64 { MeshMath.Box(center.X+rect.Left-margin,center.Y+rect.Y-rect.Height-margin,
            center.X+rect.Right+margin,center.Y+rect.Y+margin) };
        var solid=new Paths64();
        // Support exposure uses the actual hull, before inflating it for a vessel.
        physical = shape.Low == Vector2.Zero && shape.High == Vector2.Zero ? solid : new Paths64();
        foreach (var (polygon,platform) in outline.buckets.Values.SelectMany(b=>b).Distinct())
        {
            // Ragdoll ignores one-way platforms while the character is outside a hull.
            if (shape.Character && platform) { continue; }
            solid.Add(MeshMath.Expand(polygon,shape.Low,shape.High));
            if (physical != solid) { physical.Add(MeshMath.Expand(polygon,Vector2.Zero,Vector2.Zero)); }
        }
        if (shape.Character) { foreach (var contour in solid) { region.AddObstacle(contour); } }
        return Clipper.Difference(domain,solid,FillRule.NonZero);
    }

#if DEBUG
    internal static bool Blocked(Vector2 a,Vector2 b,AgentShape shape,Submarine? ignore = null)
        => OceanBlocked(a,b,shape,ignore,null);
#else
    internal static bool Blocked(Vector2 a,Vector2 b,AgentShape shape) => OceanBlocked(a,b,shape,null,null);
#endif

    internal static bool BreachClear(Submarine sub,Vector2 a,Vector2 b,AgentShape shape) =>
        !QueryWalls(a-sub.Position,b-sub.Position,shape,null,WallKind.Structure,sub);

    internal static bool ClearWithoutBody(Vector2 start, Vector2 end, AgentShape shape, Body body) =>
        BlockingVessel(start,end,shape) == null &&
        !NavigationWorld.Instance.OceanClearanceBlocked(start,end,shape,null) &&
        !QueryWalls(start,end,shape,null,WallKind.Terrain,ignore:body) &&
        !QueryWalls(start,end,shape,null,WallKind.MovingTerrain,ignore:body);

    // A Hull describes a room, not necessarily a solid wall. Sweep live fixtures so
    // that open decks and destroyed wall sections do not create phantom contacts.
    internal static Vector2? FirstWallContact(Submarine vessel, Vector2 from, Vector2 to, AgentShape shape)
    {
        if (cache.TryGetValue(vessel, out var outline) &&
            !outline.Overlaps(Vector2.Min(from, to) + shape.Low, Vector2.Max(from, to) + shape.High)) { return null; }
        var query = wallQuery ??= new();
        if (!query.Run(from - vessel.Position, to - vessel.Position, shape, null, null,
            WallKind.Structure, vessel, nearest: true)) { return null; }
        return Vector2.Lerp(from, to, query.First);
    }

    internal static bool ApproachClear(Submarine vessel, Vector2 from, Vector2 to, AgentShape shape) =>
        !OceanBlocked(from, to, shape, vessel, null) &&
        !NavigationWorld.Instance.OceanClearanceBlocked(from, to, shape, null);

#if DEBUG
    // The diagnostic probe requests every collision interval along the segment.
    internal static bool SegmentBlocked(RegionKey key, Vector2 a, Vector2 b, AgentShape shape,
        Submarine? ignore = null, List<(float Start, float End)>? spans = null)
        => TestSegment(key, a, b, shape, ignore, spans);
#else
    internal static bool SegmentBlocked(RegionKey key, Vector2 a, Vector2 b, AgentShape shape, Submarine? ignore = null)
        => TestSegment(key, a, b, shape, ignore, null);
#endif

    private static bool TestSegment(RegionKey key, Vector2 a, Vector2 b, AgentShape shape,
        Submarine? ignore, List<(float Start, float End)>? spans)
    {
        if (key.Hull != null) { return false; }
        if (!key.IsShell) { return OceanBlocked(a,b,shape,ignore,spans); }
        bool hit = Level.Loaded != null && QueryWalls(a,b,shape,spans,WallKind.Terrain,ignore:key.Surface?.Body);
        if (hit && spans == null) { return true; }
        var lo = Vector2.Min(a,b)+shape.Low;
        var hi = Vector2.Max(a,b)+shape.High;
        foreach (var sub in Submarine.Loaded)
        {
            if (sub == key.Exterior || sub.Removed) { continue; }
            var offset = sub.Position;
            if (cache.TryGetValue(sub,out var outline))
            {
                if (!outline.Overlaps(lo,hi)) { continue; }
            }
            else
            {
                var r = sub.Borders; var p = sub.WorldPosition;
                if (hi.X<p.X+r.Left || lo.X>p.X+r.Right || hi.Y<p.Y+r.Y-r.Height || lo.Y>p.Y+r.Y) { continue; }
            }
            // Structure bodies live in the other submarine's physics frame,
            // including when the two boats are docked at a common port.
            if (!QueryWalls(a-offset,b-offset,shape,spans,WallKind.Structure,sub)) { continue; }
            if (spans == null) { return true; }
            hit = true;
        }
        return hit;
    }

    private static bool OceanBlocked(Vector2 a,Vector2 b,AgentShape shape,Submarine? ignore,List<(float,float)>? spans)
    {
        bool hit = BlockingVessel(a,b,shape,ignore,spans) != null;
        if (hit && spans == null) { return true; }
        return NavigationWorld.Instance.MovingObstacleNear(Vector2.Min(a,b)+shape.Low,Vector2.Max(a,b)+shape.High) &&
            QueryWalls(a,b,shape,spans,WallKind.MovingTerrain) || hit;
    }

    [ThreadStatic] private static WallQuery? wallQuery;

    private enum WallKind { Terrain, MovingTerrain, Structure }

#if CLIENT
    // The preview uses the same solid fixtures and clearance as the segment
    // tests. Return contours in the face's frame so a moving mesh stays local.
    internal static Paths64 PreviewObstacles(Face face,AgentShape shape)
    {
        var result = new Paths64();
        var region = face.Region;
        if (region.Key.Hull != null) { return result; }
        var a = region.ToWorld(face.Vertices[0]);
        var b = region.ToWorld(face.Vertices[1]);
        var c = region.ToWorld(face.Vertices[2]);
        var lo = Vector2.Min(a,Vector2.Min(b,c))+shape.Low;
        var hi = Vector2.Max(a,Vector2.Max(b,c))+shape.High;
        void Add(IEnumerable<Vector2> vertices)
        {
            const int scale = PreviewConnectivity.ClipScale;
            var expanded = MeshMath.Expand(vertices.Select(p=>(p-a)*scale),shape.Low*scale,shape.High*scale);
            // Translating relative to a face vertex preserves sub-unit precision
            // even far from the level origin. Only moving surfaces can rotate.
            if (region.Key.Surface == null)
            {
                var origin = MeshMath.Pt(face.Vertices[0]*scale);
                result.Add(new Path64(expanded.Select(p=>new Point64(p.X+origin.X,p.Y+origin.Y))));
            }
            else
            {
                result.Add(new Path64(expanded.Select(p=>MeshMath.Pt(region.ToLocal(a+MeshMath.Vec(p)/scale)*scale))));
            }
        }
        void Fixtures(WallKind kind,Submarine? owner = null)
        {
            var offset = owner?.Position ?? Vector2.Zero;
            var bounds = new AABB(ConvertUnits.ToSimUnits(lo-offset),ConvertUnits.ToSimUnits(hi-offset));
            GameMain.World.QueryAABB(f =>
            {
                if (f.Body != region.Key.Surface?.Body && Solid(f,kind,owner) && f.Shape is PolygonShape poly)
                { Add(poly.Vertices.Select(v => ConvertUnits.ToDisplayUnits(f.Body.GetWorldPoint(v))+offset)); }
                return true;
            },ref bounds);
        }
        if (region.Key.IsShell)
        {
            Fixtures(WallKind.Terrain);
            foreach (var sub in Submarine.Loaded)
            {
                if (sub == region.Key.Exterior || sub.Removed) { continue; }
                if (cache.TryGetValue(sub,out var other) && !other.Overlaps(lo,hi)) { continue; }
                Fixtures(WallKind.Structure,sub);
            }
            return result;
        }
        if (NavigationWorld.Instance.MovingObstacleNear(lo,hi)) { Fixtures(WallKind.MovingTerrain); }
        foreach (var outline in mobile)
        {
            if (outline.sub.Removed || shape.Vessel?.IsConnectedTo(outline.sub) == true || !outline.Overlaps(lo,hi)) { continue; }
            var offset = outline.sub.Position;
            var seen = new HashSet<Vector2[]>();
            for (int x=Bucket(lo.X-offset.X); x<=Bucket(hi.X-offset.X); x++)
                for (int y=Bucket(lo.Y-offset.Y); y<=Bucket(hi.Y-offset.Y); y++)
                    if (outline.buckets.TryGetValue((x,y),out var candidates))
                        foreach (var (poly,platform) in candidates)
                        { if ((!shape.Character || !platform) && seen.Add(poly)) { Add(poly.Select(p => p+offset)); } }
        }
        return result;
    }
#endif

    private bool Overlaps(Vector2 lo,Vector2 hi)
    {
        var p = sub.Position;
        return hi.X>=min.X+p.X && lo.X<=max.X+p.X && hi.Y>=min.Y+p.Y && lo.Y<=max.Y+p.Y;
    }

    private static bool Solid(Fixture fixture,WallKind kind,Submarine? owner) =>
        !fixture.IsSensor && fixture.Body.Enabled && (kind switch
        {
            WallKind.Structure => (fixture.CollisionCategories & Physics.CollisionWall) != 0 &&
                fixture.Body.UserData is Structure { HasBody:true, Removed:false, IsPlatform:false, StairDirection:Direction.None } wall &&
                wall.Submarine == owner,
            WallKind.MovingTerrain => NavigationWorld.Instance.IsMovingSurface(fixture.Body) && MovingSurface.IsSolid(fixture),
            _ => (fixture.CollisionCategories & Physics.CollisionLevel) != 0 &&
                (fixture.UserData is VoronoiCell || fixture.Body.UserData is LevelWall)
        });

    private static bool QueryWalls(Vector2 a,Vector2 b,AgentShape shape,List<(float,float)>? spans,WallKind kind,
        Submarine? owner = null,Body? ignore = null) => (wallQuery ??= new()).Run(a,b,shape,spans,ignore,kind,owner);

    private sealed class WallQuery
    {
        private readonly Func<Fixture,bool> visit;
        private Vector2 a, b;
        private AgentShape shape;
        private List<(float Start,float End)>? spans;
        private bool hit;
        private bool nearest;
        internal float First { get; private set; }
        private WallKind kind;
        private Submarine? owner;
        private Body? ignore;

        internal WallQuery() => visit = Visit;

        internal bool Run(Vector2 start, Vector2 end, AgentShape agent, List<(float,float)>? intervals, Body? ignored,
            WallKind queryKind, Submarine? structureOwner, bool nearest = false)
        {
            a = start; b = end; shape = agent; spans = intervals; hit = false;
            this.nearest = nearest;
            First = 1;
            ignore = ignored; kind = queryKind; owner = structureOwner;
            var bounds = new AABB(ConvertUnits.ToSimUnits(Vector2.Min(a,b) + shape.Low),
                                  ConvertUnits.ToSimUnits(Vector2.Max(a,b) + shape.High));
            GameMain.World.QueryAABB(visit,ref bounds);
            spans = null;
            ignore = null;
            owner = null;
            return hit;
        }

        private bool Visit(Fixture fixture)
        {
            if (fixture.Body == ignore || !Solid(fixture,kind,owner)) { return true; }
            if (fixture.Shape is CircleShape circle && kind == WallKind.MovingTerrain)
            {
                Span<Vector2> outline = stackalloc Vector2[16];
                MovingSurface.CircleVertices(fixture.Body,circle,outline);
                return Test(outline);
            }
            if (fixture.Shape is not PolygonShape polygon) { return true; }
            Span<Vector2> vertices = stackalloc Vector2[polygon.Vertices.Count];
            for (int i = 0; i < vertices.Length; i++)
            { vertices[i] = ConvertUnits.ToDisplayUnits(fixture.Body.GetWorldPoint(polygon.Vertices[i])); }
            return Test(vertices);
        }

        private bool Test(Span<Vector2> vertices)
        {
            if (!SweptBoxIntersects(vertices,a,b,shape,out var interval)) { return true; }
            hit = true;
            if (nearest) { First = Math.Min(First, interval.Start); return First > 0; }
            spans?.Add(interval);
            return spans != null;
        }
    }

    internal static Submarine? BlockingVessel(Vector2 a,Vector2 b,AgentShape shape,Submarine? ignore = null,List<(float,float)>? spans = null)
    {
        if (!NavigationWorld.Instance.Frozen) { return null; }
        Submarine? hit = null;
        var lo = Vector2.Min(a,b) + shape.Low;
        var hi = Vector2.Max(a,b) + shape.High;
        foreach (var outline in mobile)
        {
            var vessel = outline.sub;
            if (vessel.Removed || vessel == ignore || shape.Vessel?.IsConnectedTo(vessel) == true) { continue; }
            var r = vessel.Borders; var p = vessel.WorldPosition;
            if (hi.X < p.X+r.Left || lo.X > p.X+r.Right || hi.Y < p.Y+r.Y-r.Height || lo.Y > p.Y+r.Y) { continue; }
            var offset = vessel.Position;
            int right = Bucket(hi.X-offset.X), top = Bucket(hi.Y-offset.Y);
            for (int x=Bucket(lo.X-offset.X);x<=right;x++)
                for (int y=Bucket(lo.Y-offset.Y);y<=top;y++)
                    if (outline.buckets.TryGetValue((x,y),out var polygons))
                    {
                        foreach (var (polygon,platform) in polygons)
                        {
                            if (shape.Character && platform) { continue; }
                            if (!SweptBoxIntersects(polygon,a-offset,b-offset,shape,out var interval)) { continue; }
                            if (spans == null) { return vessel; }
                            spans.Add(interval);
                            hit = vessel;
                        }
                    }
        }
        return hit;
    }

    internal static bool SweptBoxIntersects(ReadOnlySpan<Vector2> polygon,Vector2 a,Vector2 b,AgentShape shape,
        out (float Start,float End) interval, float tolerance = 0)
        => SweepBounds(polygon,a,b,new(shape.Left,shape.Bottom,shape.Right,shape.Top),out interval,tolerance);

    internal static bool SweepBounds(ReadOnlySpan<Vector2> polygon,Vector2 a,Vector2 b,NavBounds shape,
        out (float Start,float End) interval, float tolerance = 0)
    {
        float enter=0, leave=1;
        interval = default;
        bool Clip(Vector2 axis, ReadOnlySpan<Vector2> vertices)
        {
            float min=float.PositiveInfinity,max=float.NegativeInfinity;
            foreach (var v in vertices)
            { float d=Vector2.Dot(axis,v); min=Math.Min(min,d); max=Math.Max(max,d); }
            float x1=axis.X*shape.Left,x2=axis.X*shape.Right,y1=axis.Y*shape.Bottom,y2=axis.Y*shape.Top;
            min-=Math.Max(x1,x2)+Math.Max(y1,y2);
            max-=Math.Min(x1,x2)+Math.Min(y1,y2);
            // Touching a baked solid at the exact clearance limit is legal.
            float inset = tolerance * axis.Length();
            min += inset; max -= inset;
            if (min >= max) { return false; }
            float start=Vector2.Dot(a,axis), speed=Vector2.Dot(b-a,axis);
            if (Math.Abs(speed)<0.00001f) { return start>=min && start<=max; }
            float t1=(min-start)/speed,t2=(max-start)/speed;
            enter=Math.Max(enter,Math.Min(t1,t2)); leave=Math.Min(leave,Math.Max(t1,t2));
            return enter<=leave;
        }
        if (!Clip(Vector2.UnitX,polygon) || !Clip(Vector2.UnitY,polygon)) { return false; }
        for (int i=0;i<polygon.Length;i++)
        {
            var d=polygon[(i+1)%polygon.Length]-polygon[i];
            if (d.X!=0 && d.Y!=0 && !Clip(new(-d.Y,d.X),polygon)) { return false; }
        }
        interval = (enter,leave);
        return true;
    }

    private static readonly Vector2[] capsuleAxes = Enumerable.Range(1,15)
        .Select(i => new Vector2(MathF.Cos(i*MathF.PI/16),MathF.Sin(i*MathF.PI/16))).ToArray();

    internal static bool SweepCapsule(ReadOnlySpan<Vector2> polygon,Vector2 a,Vector2 b,NavBounds shape,
        out (float Start,float End) interval)
    {
        // The box gives a conservative broad phase and the two axial cuts.
        if (!SweepBounds(polygon,a,b,shape,out interval,0.01f)) { return false; }
        var (enter,leave) = interval;
        bool Clip(Vector2 axis, ReadOnlySpan<Vector2> vertices)
        {
            float min = float.PositiveInfinity, max = float.NegativeInfinity;
            foreach (var v in vertices)
            {
                float d = Vector2.Dot(axis,v);
                min = Math.Min(min,d);
                max = Math.Max(max,d);
            }
            // Support function of a vertical segment swept by a disc.
            float pad = (shape.Right-0.01f)*axis.Length() + (shape.Top-shape.Right)*Math.Abs(axis.Y);
            float origin = Vector2.Dot(a,axis), speed = Vector2.Dot(b-a,axis);
            min -= pad;
            max += pad;
            if (Math.Abs(speed) < 0.00001f) { return origin >= min && origin <= max; }
            float t1 = (min-origin)/speed, t2 = (max-origin)/speed;
            enter = Math.Max(enter,Math.Min(t1,t2));
            leave = Math.Min(leave,Math.Max(t1,t2));
            return enter <= leave;
        }
        for (int i = 0; i < polygon.Length; i++)
        {
            var edge = polygon[(i+1)%polygon.Length]-polygon[i];
            if (edge.X != 0 && edge.Y != 0 && !Clip(new(-edge.Y,edge.X),polygon)) { return false; }
        }
        // Extra separating axes conservatively bound rounded corner contacts.
        foreach (var axis in capsuleAxes) { if (!Clip(axis,polygon)) { return false; } }
        interval = (enter,leave);
        return true;
    }

    internal static void Dirty(Submarine? sub)
    {
        if (sub != null) { cache.Remove(sub); }
    }
    internal static void Remove(Submarine sub)
    {
        cache.Remove(sub);
        fixedScenes.Remove(sub);
        mobile = Array.FindAll(mobile,o => o.sub != sub);
    }

    private static IEnumerable<ExteriorObstacles> Nearby(RegionKey key, AgentShape shape)
    {
        float size = RegionKey.TileSize, x = key.X * size, y = key.Y * size;
        foreach (var vessel in fixedScenes)
        {
            var b = vessel.Borders;
            Vector2 pos = vessel.WorldPosition;
            if (b.Right + pos.X - shape.Left < x || b.Left + pos.X - shape.Right > x + size ||
                b.Y + pos.Y - shape.Bottom < y || b.Y - b.Height + pos.Y - shape.Top > y + size) { continue; }
            if (!cache.TryGetValue(vessel, out var outlines)) { cache[vessel] = outlines = new(vessel); }
            yield return outlines;
        }
    }

    internal static void AddTo(Paths64 blocked, RegionKey key, AgentShape shape)
    {
        foreach (var outline in Nearby(key, shape))
        {
            Vector2 offset = outline.sub.Position;
            var origin = new Vector2(key.X, key.Y) * RegionKey.TileSize - offset;
            var lo = origin + shape.Low;
            var hi = origin + new Vector2(RegionKey.TileSize) + shape.High;
            var seen = new HashSet<Vector2[]>();
            for (int x = Bucket(lo.X); x <= Bucket(hi.X); x++)
                for (int y = Bucket(lo.Y); y <= Bucket(hi.Y); y++)
                {
                    if (!outline.buckets.TryGetValue((x, y), out var local)) { continue; }
                    foreach (var (points,platform) in local)
                    {
                        if ((!shape.Character || !platform) && seen.Add(points)) { blocked.Add(MeshMath.Expand(points.Select(p => p + offset), shape.Low, shape.High)); }
                    }
                }
        }
    }
}
