using Barotrauma;
using Barotrauma.Items.Components;
using Clipper2Lib;
using FarseerPhysics;
using FarseerPhysics.Collision.Shapes;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;
using Voronoi2;
using System.Runtime.CompilerServices;

namespace PathFindingRework;

internal readonly record struct CrouchClearance(int HalfWidth, int HalfHeight, int HeightFromFloor)
{
    internal static CrouchClearance FromSize(float width, float height, float floorClearance) =>
        new((int)MathF.Ceiling(width / 2), (int)MathF.Ceiling(height / 2),
            Math.Max(1, (int)MathF.Ceiling(floorClearance + height / 2 - 0.001f)));
}

internal readonly record struct AgentShape(int Left, int Bottom, int Right, int Top, bool Character, Submarine? Vessel,
    Identifier Species = default, bool Carried = false, bool Walk = true, bool Climb = true, Character? Actor = null,
    CrouchClearance Crouch = default, bool Crouches = false, Point GroundedHalfSize = default)
{
    internal bool CanCrouch => Crouch.HeightFromFloor > 0 && Crouch.HalfHeight < Top && !Carried;
    internal Vector2 Low => Crouches ? new(-Crouch.HalfWidth,-Crouch.HalfHeight) : new(Left,Bottom);
    internal Vector2 High => Crouches ? new(Crouch.HalfWidth,Crouch.HalfHeight) : new(Right,Top);
    internal int RequiredOpening(Gap gap) => Crouches
        ? 2 * (gap.IsHorizontal ? Crouch.HalfHeight : Crouch.HalfWidth)
        : gap.IsHorizontal ? Top - Bottom : Right - Left;
    internal static AgentShape Swimmer(float width, float height)
    {
        int x = (int)Math.Ceiling(width / 2), y = (int)Math.Ceiling(height / 2);
        return new(-x, -y, x, y, true, null);
    }

    internal static AgentShape ForCharacter(AIController ai, float minWidth = 0)
    {
        var actor = ai.Character;
        var shape = Swimmer(Math.Max(minWidth, ConvertUnits.ToDisplayUnits(ai.ColliderWidth)), ConvertUnits.ToDisplayUnits(ai.ColliderLength)) with
        {
            Species = actor.SpeciesName, Carried = actor.SelectedBy != null,
            Walk = actor.AnimController.CanWalk, Climb = actor.CanClimb, Actor = actor
        };
        if (shape.Walk && !shape.Climb && actor.AnimController is FishAnimController { CurrentGroundedParams: { } grounded })
        {
            float angle = grounded.ColliderStandAngleInRadians;
            float cos = Math.Abs(MathF.Cos(angle)), sin = Math.Abs(MathF.Sin(angle));
            var size = ConvertUnits.ToDisplayUnits(new Vector2(ai.ColliderWidth, ai.ColliderLength));
            shape = shape with { GroundedHalfSize = new(
                (int)MathF.Ceiling(Math.Max(minWidth, cos * size.X + sin * size.Y) / 2 - 0.001f),
                (int)MathF.Ceiling((sin * size.X + cos * size.Y) / 2 - 0.001f)) };
        }
        if (ai is HumanAIController && actor.AnimController is HumanoidAnimController anim &&
            anim.TryGetCollider(1,out var collider))
        {
            var size = ConvertUnits.ToDisplayUnits(collider.GetSize());
            shape = shape with { Crouch = CrouchClearance.FromSize(Math.Max(minWidth,size.X),size.Y,
                ConvertUnits.ToDisplayUnits(anim.ColliderHeightFromFloor)) };
        }
        return shape;
    }

    internal AgentShape? Crouching() => Walk && CanCrouch ? this with { Crouches = true } : null;

    internal static AgentShape ForCollider(RagdollParams.ColliderParams collider)
    {
        float scale = collider.Ragdoll.LimbScale;
        float radius = ConvertUnits.ToSimUnits(collider.Radius) * scale;
        float width = ConvertUnits.ToSimUnits(collider.Width) * scale;
        float height = ConvertUnits.ToSimUnits(collider.Height) * scale;
        var size = PhysicsBody.DefineBodyShape(radius,width,height) switch
        {
            PhysicsBody.Shape.Circle => new Vector2(2 * radius),
            PhysicsBody.Shape.Capsule => new Vector2(2 * radius,height + 2 * radius),
            PhysicsBody.Shape.HorizontalCapsule => new Vector2(width + 2 * radius,2 * radius),
            _ => new Vector2(width,height)
        };
        size = ConvertUnits.ToDisplayUnits(size);
        return Swimmer(size.X,size.Y);
    }
}

internal readonly record struct RegionKey(Hull? Hull, int X, int Y,Submarine? Exterior = null, MovingSurface? Surface = null)
{
    internal Submarine? Frame => Hull?.Submarine ?? Exterior;
    internal bool RequiresDockingAccess => Hull?.Submarine?.Info.Type is SubmarineType.Player or SubmarineType.AIControlled;
    internal bool IsShell => Exterior != null || Surface != null;
    internal bool IsOcean => Hull == null && !IsShell;
    internal static RegionKey Shell(Submarine sub) => new(null,0,0,sub);
    internal const int TileSize = Level.GridCellSize;
    internal static RegionKey Room(Hull h) => new(h, 0, 0);
    internal static RegionKey Ocean(Vector2 p) => new(null, (int)Math.Floor(p.X / TileSize), (int)Math.Floor(p.Y / TileSize));
}

internal sealed class Region
{
    internal readonly RegionKey Key;
    internal readonly bool RequiresDockingAccess;
    internal readonly List<Face> RawFaces = new();
    private List<Face>? reachableFaces;
    internal IReadOnlyList<Face> Faces => reachableFaces ?? RawFaces;
    internal long ReachabilityVersion = -1;
    internal readonly List<FaceIsland> Islands = new();
    internal void Filter(Func<FaceIsland, bool> reachable)
    {
        bool changed = false;
        foreach (var island in Islands)
        {
            bool allowed = reachable(island);
            changed |= island.Reachable != allowed;
            island.Reachable = allowed;
        }
        if (reachableFaces != null && !changed) { return; }
        reachableFaces = new List<Face>(RawFaces.Count);
        foreach (var island in Islands)
        { if (island.Reachable) { reachableFaces.AddRange(island.Faces); } }
    }
    internal IReadOnlyList<(SelectiveColliderComponent Component, bool Enabled)> Switches => switches;
    internal readonly List<(Face Face, Portal Edge)> Boundary = new();
    internal readonly List<Ladder> Ladders = new();
    internal readonly Dictionary<Gap,PassageAnchor> Passages = new();
    private Dictionary<Gap,PassageAnchor>? crouchPassages;
    internal bool PassagesPrepared, CrouchPassagesPrepared;
    internal Dictionary<Gap,PassageAnchor> PassagesFor(AgentShape shape) =>
        shape.Crouches ? crouchPassages ??= new() : Passages;
    internal readonly List<(Structure Stair, Portal Segment)> StairRuns = new();
    internal readonly Dictionary<Face, List<(Face To, Vector2 Start, Vector2 End, Structure Platform)>> Drops = new();
    private readonly List<(Vector2 Top, Structure Platform)> platformTops = new();
    [ThreadStatic] private static List<(float Start, float End)>? walkIntervals;
    private readonly List<(SelectiveColliderComponent Component, bool Enabled)> switches = new();
    internal bool SwitchesChanged => switches.Any(s => s.Component.Item.Removed || s.Component.ColliderEnabled != s.Enabled);
    internal bool Obsolete;
    private readonly Dictionary<(int, int, Level.Cave?), Level.Tunnel?> tunnels = new();
    internal Level.Tunnel? TunnelAt(Level level, Vector2 world, Level.Cave? cave)
    {
        var key = ((int)Math.Floor(world.X / 512), (int)Math.Floor(world.Y / 512), cave);
        if (tunnels.TryGetValue(key, out var found)) { return found; }
        Vector2 sample = new(key.Item1 * 512 + 256, key.Item2 * 512 + 256);
        float best = float.PositiveInfinity;
        foreach (var tunnel in cave?.Tunnels ?? level.Tunnels)
        {
            for (int i = 1; i < tunnel.Nodes.Count; i++)
            {
                var a = tunnel.Nodes[i - 1]; var b = tunnel.Nodes[i];
                float d = Vector2.DistanceSquared(sample, MeshMath.Closest(new(a.X, a.Y), new(b.X, b.Y), sample));
                if (d < best) { best = d; found = tunnel; }
            }
        }
        return tunnels[key] = found;
    }
    internal readonly bool FixedRoom;
    private readonly Vector2 bakeOffset;
#if CLIENT
    internal Vector2 BakeOffset => bakeOffset;
    internal (Paths64 Walk, Paths64 Climb, Paths64 Crouch)? DryPreview { get; private set; }
#endif
    internal Vector2 Offset => FixedRoom ? Vector2.Zero : Key.Frame?.Position ?? Key.Surface?.Position ?? Vector2.Zero;
    internal Vector2 ToWorld(Vector2 point) => Key.Surface?.ToWorld(point) ?? point+Offset;
    internal Vector2 ToLocal(Vector2 point) => Key.Surface?.ToLocal(point) ?? point-Offset;

    internal Region(RegionKey key, AgentShape shape, bool empty = false, bool includeWater = true)
    {
        Key = key;
        RequiresDockingAccess = key.RequiresDockingAccess;
        if (empty) { return; }
        FixedRoom = key.Hull != null && ExteriorObstacles.IsFixedScene(key.Frame);
        bakeOffset = FixedRoom ? key.Frame!.Position : Vector2.Zero;
        var open = new Dictionary<(Point64, Point64), (Face, Portal)>();
        if (key.Hull is Hull h)
        {
            bool wetRoom = includeWater && h.WaterVolume > 0;
            bool captureDryPreview = false;
#if CLIENT
            captureDryPreview = wetRoom && shape == NavigationWorld.Instance.CrewShape;
#endif
            var walking = new Paths64();
            var free = Indoor(h, shape, walking, wetRoom, captureDryPreview, out var previewFree);
            if (free.Count == 0 && !shape.CanCrouch) { return; }
            var dry = free;
            if (wetRoom)
            {
                var r = h.Rect;
                float surface = h.WaterPercentage > 99 ? r.Y : Math.Min(r.Y,h.Surface + Math.Max(8,shape.Top));
                var wet = new Paths64 { MeshMath.Box(r.Left,r.Y-r.Height,r.Right,surface) };
                AddTriangles(Clipper.Intersect(free,wet,FillRule.NonZero),NavAction.Swim);
                dry = Clipper.Difference(free,wet,FillRule.NonZero);
            }
            AddTriangles(Clipper.Intersect(dry,walking,FillRule.NonZero),NavAction.Walk);
            AddTriangles(Clipper.Difference(dry,walking,FillRule.NonZero),NavAction.Climb);
#if CLIENT
            Paths64? previewCrouch = null;
#endif
            if (shape.CanCrouch)
            {
                var crouchFloor = new Paths64();
                var crouchFree = Indoor(h,shape with { Crouches = true },crouchFloor,wetRoom,captureDryPreview,out var previewCrouchFree);
                var extra = Clipper.Difference(Clipper.Intersect(crouchFree,crouchFloor,FillRule.NonZero),free,FillRule.NonZero);
                // The crouch-only clearance stays in the mesh when the hull floods.
                AddTriangles(extra,NavAction.Crouch);
#if CLIENT
                if (previewFree != null && previewCrouchFree != null)
                { previewCrouch = Clipper.Difference(Clipper.Intersect(previewCrouchFree,crouchFloor,FillRule.NonZero),previewFree,FillRule.NonZero); }
#endif
            }
#if CLIENT
            if (previewFree != null)
            {
                DryPreview = (Clipper.Intersect(previewFree,walking,FillRule.NonZero),
                    Clipper.Difference(previewFree,walking,FillRule.NonZero), previewCrouch ?? []);
            }
#endif
            // The waterline or a ladder landing can split only one side of a
            // shared edge. Join the nonzero overlap between the two media.
            var seams = open.Values.ToArray();
            for (int i=0;i<seams.Length;i++)
                for (int j=i+1;j<seams.Length;j++)
                {
                    var (a,ea)=seams[i]; var (b,eb)=seams[j];
                    if (a.Mode != b.Mode && Vector2.Dot(ea.B-ea.A,eb.B-eb.A)<0 &&
                        MeshMath.Overlap(ea,eb,out var overlap))
                    { a.Neighbors.Add((b,overlap)); b.Neighbors.Add((a,new(overlap.B,overlap.A))); }
                }
        }
        else if (key.Exterior is Submarine sub) { AddTriangles(ExteriorObstacles.Shell(sub,shape),NavAction.Swim); }
        else if (key.Surface is MovingSurface surface) { AddTriangles(surface.Shell(shape),NavAction.Swim); }
        else { AddTriangles(Outdoors(key,shape),NavAction.Swim); }
        void AddTriangles(Paths64 area,NavAction mode)
        {
            if (area.Count == 0) { return; }
            Clipper.Triangulate(area,out var triangles);
            foreach (var t in triangles)
            {
            var face = new Face(this, MeshMath.Vec(t[0])+bakeOffset, MeshMath.Vec(t[1])+bakeOffset,
                MeshMath.Vec(t[2])+bakeOffset) { Mode = mode };
            RawFaces.Add(face);
            for (int i = 0; i < 3; i++)
            {
                var edge = new Portal(face.Vertices[i], face.Vertices[(i + 1) % 3]);
                var a = MeshMath.Pt(edge.A); var b = MeshMath.Pt(edge.B);
                var pair = a.X < b.X || a.X == b.X && a.Y < b.Y ? (a, b) : (b, a);
                if (open.Remove(pair, out var other))
                {
                    face.Neighbors.Add((other.Item1, edge));
                    other.Item1.Neighbors.Add((face, other.Item2));
                }
                else { open.Add(pair, (face, edge)); }
            }
            }
        }
        Boundary.AddRange(open.Values);
        var stack = new Stack<Face>();
        foreach (var face in RawFaces)
        {
            if (face.Island != null) { continue; }
            var island = new FaceIsland();
            Islands.Add(island);
            face.Island = island;
            stack.Push(face);
            while (stack.TryPop(out var current))
            {
                island.Faces.Add(current);
                foreach (var neighbor in current.Neighbors)
                {
                    if (neighbor.Face.Island != null || neighbor.Face.Mode != current.Mode) { continue; }
                    neighbor.Face.Island = island;
                    stack.Push(neighbor.Face);
                }
            }
        }
        foreach (var (physicsTop, platform) in platformTops)
        {
            if (Key.Hull is not Hull platformHull || platformHull.Surface >= physicsTop.Y) { continue; }
            var top = physicsTop + bakeOffset;
            var source = Project(top + Offset, 20);
            if (source.Face == null) { continue; }
            Face? dest = null;
            float landingY = float.NegativeInfinity;
            foreach (var f in Faces)
            {
                for (int i = 0; i < 3; i++)
                {
                    Vector2 a = f.Vertices[i], b = f.Vertices[(i + 1) % 3];
                    if (a.X == b.X || top.X < Math.Min(a.X, b.X) || top.X > Math.Max(a.X, b.X)) { continue; }
                    float y = a.Y + (top.X - a.X) / (b.X - a.X) * (b.Y - a.Y);
                    if (y >= top.Y - 48 || y <= landingY) { continue; }
                    landingY = y; dest = f;
                }
            }
            if (dest == null || dest == source.Face) { continue; }
            Vector2 landing = new(top.X, landingY);
            if (Submarine.PickBody(ConvertUnits.ToSimUnits(physicsTop), ConvertUnits.ToSimUnits(landing-bakeOffset),
                collisionCategory: Physics.CollisionWall, customPredicate: f => f.Body.UserData is Structure { IsPlatform: false, StairDirection: Direction.None }) != null) { continue; }
            if (!Drops.TryGetValue(source.Face, out var exits)) { Drops[source.Face] = exits = []; }
            exits.Add((dest, source.Point - Offset, landing, platform));
        }
    }

    internal (Face? Face, Vector2 Point) Project(Vector2 world, float maxDistance, Func<Face, Vector2, bool>? allowed = null,
        Func<Vector2, float>? preference = null, bool raw = false)
    {
        Vector2 p = ToLocal(world), result = default;
        if (!raw && reachableFaces != null && reachableFaces.Count < RawFaces.Count &&
            RawFaces.Any(f => !f.Island.Reachable && Vector2.DistanceSquared(p, f.Closest(p)) < 0.001f))
        { return (null, default); }
        Face? best = null;
        float distance = float.PositiveInfinity;
        foreach (Face face in raw ? RawFaces : Faces)
        {
            Vector2 q = face.Closest(p);
            float d = Vector2.DistanceSquared(p, q);
            if (d > maxDistance * maxDistance) { continue; }
            var projected = ToWorld(q);
            float score = d + (preference?.Invoke(projected) ?? 0);
            if (score > distance || score == distance && face.Mode == NavAction.Crouch &&
                best is { Mode: NavAction.Walk or NavAction.Climb } || allowed?.Invoke(face, projected) == false) { continue; }
            distance = score; result = projected; best = face;
            if (distance < 0.001f && face.Mode != NavAction.Crouch) { break; }
        }
        return (best, result);
    }

    internal Ladder? LadderAt(Vector2 local)
    {
        var p = local - bakeOffset;
        return Ladders.Find(l => !l.Item.Removed && !l.Item.IsHidden && !l.Item.NonInteractable &&
            Math.Abs(p.X - l.Item.Position.X) <= Math.Max(12, l.Item.Rect.Width / 2) &&
            p.Y >= l.Item.Rect.Y - l.Item.Rect.Height - 10 && p.Y <= l.Item.Rect.Y + 30);
    }

    internal Structure? StairsAt(Vector2 local) => StairRuns.Find(s =>
        Vector2.DistanceSquared(local, MeshMath.Closest(s.Segment.A, s.Segment.B, local)) < 24 * 24).Stair;

    internal static bool IsSteepAscent(RoutePoint from, RoutePoint to)
    {
        var delta = to.World - from.World;
        return delta.Y > Math.Abs(delta.X) && from.Gap == null && to.Gap == null &&
            from.Region == to.Region && from.Region.Key.Hull != null;
    }

    internal static bool IsDirectAscent(RoutePoint from, RoutePoint to) =>
        IsSteepAscent(from,to) && from.Region.CoversWalkingSegment(from.World, to.World);

    internal bool CoversWalkingSegment(Vector2 from, Vector2 to, bool useLadder = false, bool useCrouch = false)
    {
        var a = ToLocal(from);
        var b = ToLocal(to);
        bool Allows(Face face) => face.Mode == NavAction.Walk || useCrouch && face.Mode == NavAction.Crouch ||
            useLadder && face.Mode == NavAction.Climb;
        if (a == b) { return Project(from, 1, (face, _) => Allows(face), raw: true).Face != null; }
        var intervals = walkIntervals ??= new();
        intervals.Clear();
        foreach (var face in RawFaces)
        {
            if (Allows(face) && face.Clip(a, b, out float start, out float end))
            { intervals.Add((start, end)); }
        }
        // Path views round waypoint positions to integer coordinates.
        float endpointTolerance = Math.Min(1 / Vector2.Distance(a,b), 0.05f);
        intervals.Sort();
        float covered = 0;
        foreach (var (start, end) in intervals)
        {
            if (start > covered + (covered == 0 ? endpointTolerance : 0.00001f)) { return false; }
            covered = Math.Max(covered, end);
            if (covered >= 1 - endpointTolerance) { return true; }
        }
        return false;
    }

    private static IEnumerable<Portal> StairTreads(Structure stair)
    {
        if (stair.Bodies == null) { yield break; }
        foreach (var body in stair.Bodies)
        {
            if (!body.Enabled) { continue; }
            foreach (var fixture in body.FixtureList)
            {
                if (fixture.IsSensor || fixture.Shape is not PolygonShape p) { continue; }
                // The top edge of the rotated collision rectangle faces upward.
                // The sprite bounds can have a different slope, size and offset.
                var polygon = MeshMath.Expand(p.Vertices.Select(v => ConvertUnits.ToDisplayUnits(body.GetWorldPoint(v))), Vector2.Zero, Vector2.Zero);
                Portal top = default;
                float longest = 0;
                for (int i = 0; i < polygon.Count; i++)
                {
                    var a = MeshMath.Vec(polygon[i]); var b = MeshMath.Vec(polygon[(i+1)%polygon.Count]);
                    if (a.X <= b.X || Vector2.DistanceSquared(a,b) <= longest) { continue; }
                    top = new(b,a); longest = Vector2.DistanceSquared(a,b);
                }
                if (longest > 0) { yield return top; }
            }
        }
    }

    private static bool Near(Rectangle a, Rectangle b, float margin)
        => a.Left <= b.Right + margin && a.Right >= b.Left - margin && a.Y >= b.Y - b.Height - margin && a.Y - a.Height <= b.Y + margin;

    private Paths64 Indoor(Hull h, AgentShape agent, Paths64 walking, bool wetRoom, bool captureDryPreview, out Paths64? previewFree)
    {
        var r = h.Rect;
        float floorOffset = agent.Crouches ? agent.Crouch.HeightFromFloor : WayPoint.WayPointHeightFromFloor;
        float bottom = r.Y - r.Height;
        float stand = agent.Crouches ? floorOffset : Math.Min(floorOffset, h.Rect.Height * 0.65f);
        var domain = new Paths64 { MeshMath.Box(r.X, bottom, r.Right, r.Y) };
        var allowed = new Paths64();
        var solid = new Paths64();
        bool rotated = agent.GroundedHalfSize != default && !agent.Crouches;
        var groundedSize = agent.GroundedHalfSize.ToVector2();
        float stairSupportSpan = rotated ? Math.Max(0, groundedSize.X - groundedSize.Y) : 0;
        Paths64? swimSolids = rotated && wetRoom ? new() : null;
        var floors = new List<Portal>();
        var treads = new List<(Structure Stair,Portal Surface)>();
        void Band(Vector2 a, Vector2 b, float height)
        {
            if (!agent.Walk || b.X <= a.X) { return; }
            var up = new Vector2(0, height);
            // Low ceilings can press the crouched collider below its nominal
            // ride height. Solid clipping still requires the full capsule to fit.
            var down = agent.Crouches ? new Vector2(0, height + 20) : up;
            Path64 band = [MeshMath.Pt(a - down), MeshMath.Pt(b - down), MeshMath.Pt(b + up), MeshMath.Pt(a + up)];
            allowed.Add(band);
            walking.Add(band);
        }

        foreach (var ladder in Ladder.List)
        {
            var item = ladder.Item;
            if (!agent.Climb || item.IsHidden || item.NonInteractable || item.Submarine != h.Submarine || !Near(r, item.Rect, 32)) { continue; }
            if (!agent.Crouches) { Ladders.Add(ladder); }
            allowed.Add(MeshMath.Box(item.Position.X - 10, item.Rect.Y - item.Rect.Height - 20, item.Position.X + 10, item.Rect.Y + 30));
        }
        if (agent.Walk && h.Submarine != null)
        {
            foreach (var stair in NavigationWorld.Instance.StairsFor(h.Submarine))
            {
                if (stair.IsDisabled || !Near(r,stair.Rect,stand + 128)) { continue; }
                foreach (var tread in StairTreads(stair)) { treads.Add((stair,tread)); }
            }
        }
        void AddSolid(IEnumerable<Vector2> points)
        {
            solid.Add(rotated ? MeshMath.Expand(points, -groundedSize, groundedSize) : MeshMath.Expand(points, agent.Low, agent.High));
            swimSolids?.Add(MeshMath.Expand(points, agent.Low, agent.High));
        }
        foreach (var wall in Structure.WallList)
        {
            if (wall.Submarine != h.Submarine || !Near(r, wall.Rect, stand + Math.Max(agent.Right, agent.Top) + 64)) { continue; }
            if (wall.StairDirection != Direction.None)
            {
                continue;
            }
            if (!wall.HasBody || wall.Bodies == null) { continue; }
            foreach (var body in wall.Bodies)
            {
                if (!body.Enabled) { continue; }
                foreach (var fixture in body.FixtureList)
                {
                    if (fixture.IsSensor || fixture.Shape is not PolygonShape poly) { continue; }
                    var vertices = poly.Vertices.Select(v => ConvertUnits.ToDisplayUnits(body.GetWorldPoint(v))).ToArray();
                    var contour = MeshMath.Expand(vertices, Vector2.Zero, Vector2.Zero);
                    for (int i = 0; i < contour.Count; i++)
                    {
                        Vector2 a = MeshMath.Vec(contour[i]), b = MeshMath.Vec(contour[(i + 1) % contour.Count]);
                        if (a.X > b.X && Math.Abs(a.Y - b.Y) <= a.X - b.X)
                        {
                            Band(b + new Vector2(0, stand), a + new Vector2(0, stand), 12);
                            if (agent.Walk) { floors.Add(new(b,a)); }
                            if (wall.IsPlatform && !agent.Crouches) { platformTops.Add(((a + b) / 2 + new Vector2(0, stand),wall)); }
                        }
                    }
                    if (!wall.IsPlatform) { AddSolid(vertices); }
                }
            }
        }
        // Adjacent deck sections can have a small lip or a narrow break between
        // their fixtures. Join their standing bands over one step; clipping below
        // still removes the character footprint wherever a solid wall intervenes.
        foreach (var leftFloor in floors)
        {
            foreach (var rightFloor in floors)
            {
                if (rightFloor.B.X <= leftFloor.B.X || rightFloor.A.X <= leftFloor.A.X) { continue; }
                float gap = rightFloor.A.X - leftFloor.B.X;
                if (gap is < -32 or > 32) { continue; }
                var from = leftFloor.B;
                var to = rightFloor.A;
                if (Math.Abs(to.Y-from.Y) > 32 || gap <= 0 && Math.Abs(to.Y-from.Y) < 1) { continue; }
                from = Vector2.Lerp(from,leftFloor.A,Math.Min(1,16 / (leftFloor.B.X-leftFloor.A.X)));
                to = Vector2.Lerp(to,rightFloor.B,Math.Min(1,16 / (rightFloor.B.X-rightFloor.A.X)));
                Band(from + Vector2.UnitY * stand,to + Vector2.UnitY * stand,12);
            }
        }
        foreach (var (stair,surface) in treads)
        {
            void Run(Vector2 a, Vector2 b)
            {
                if (a.X > b.X) { (a,b) = (b,a); }
                var run = new Portal(a,b);
                if (stairSupportSpan > 0 && b.X > a.X)
                {
                    // Either end of a long ground collider can rest on the tread.
                    // Clip this support against the rotated clearance like any other floor.
                    var up = new Vector2(0, 14);
                    var span = new Vector2(stairSupportSpan, 0);
                    Path64 band = MeshMath.Expand([a - up, b - up, b + up, a + up], -span, span);
                    allowed.Add(band);
                    walking.Add(band);
                }
                else { Band(run.A, run.B, 14); }
                if (!agent.Crouches) { StairRuns.Add((stair,run.Offset(bakeOffset))); }
            }
            // A thin Hull can divide a tall stairwell halfway up a flight.
            // Keep the character center on the same slope on both sides.
            Vector2 onStair = Vector2.UnitY * floorOffset;
            Run(surface.A + onStair,surface.B + onStair);
            // A short step can separate the physical ramp from its landing, or
            // both surfaces can overlap horizontally. Clip against solids below.
            foreach (var (end,side) in new[]{(surface.A,-1),(surface.B,1)})
            {
                foreach (var floor in floors)
                {
                    float x = Math.Clamp(end.X + side * 32, floor.A.X, floor.B.X);
                    float dx = (x-end.X)*side;
                    if (dx < 0 || dx > 48) { continue; }
                    var landing = Vector2.Lerp(floor.A,floor.B,(x-floor.A.X)/(floor.B.X-floor.A.X));
                    if (Math.Abs(landing.Y-end.Y) > 32) { continue; }
                    // Start inside the tread so a flush vertical joint gets area on both sides.
                    var inner = Vector2.Lerp(end,side < 0 ? surface.B : surface.A,Math.Min(0.5f,16/(surface.B.X-surface.A.X)));
                    Run(inner + onStair,landing + Vector2.UnitY * stand);
                }
            }
        }
        foreach (var item in Item.ItemList)
        {
            if (item.Submarine != h.Submarine || item.ParentInventory != null || !Near(r, item.Rect, 128)) { continue; }
            if (item.GetComponent<Door>() is Door door)
            {
                if ((door.linkedGap ?? item.linkedTo.OfType<Gap>().FirstOrDefault()) is { } doorGap && !SupportsDoorway(doorGap))
                { AddBody(door.Body?.FarseerBody); }
                continue;
            }
            if (item.GetComponent<SelectiveColliderComponent>() is { } selective)
            {
                if (!agent.Crouches) { switches.Add((selective, selective.ColliderEnabled)); }
                bool allowedSpecies = selective.SpeciesAllowedToPass.Contains(agent.Species);
                if (selective.ColliderEnabled && !allowedSpecies && !(agent.Carried && selective.AllowPassingIfSelectedByAnotherCharacter))
                { AddBody(selective.collider?.FarseerBody); }
            }
            if (item.body?.FarseerBody is { BodyType: BodyType.Static, Enabled: true } body) { AddBody(body); }
        }
        void AddBody(Body? body)
        {
            if (body == null) { return; }
            foreach (var fixture in body.FixtureList)
            {
                if (fixture.IsSensor || (fixture.CollidesWith & Physics.CollisionCharacter) == 0) { continue; }
                IEnumerable<Vector2> points;
                if (fixture.Shape is PolygonShape polygon) { points = polygon.Vertices.Select(v => ConvertUnits.ToDisplayUnits(body.GetWorldPoint(v))); }
                else if (fixture.Shape is CircleShape circle)
                {
                    var center = ConvertUnits.ToDisplayUnits(body.GetWorldPoint(circle.Position));
                    float radius = ConvertUnits.ToDisplayUnits(circle.Radius) / MathF.Cos(MathF.PI / 16);
                    points = Enumerable.Range(0, 16).Select(i => center + radius * new Vector2(MathF.Cos(i * MathF.Tau / 16), MathF.Sin(i * MathF.Tau / 16)));
                }
                else { continue; }
                AddSolid(points);
            }
        }
        // A door sill and the thin docking hull can have their supporting fixture in the other submarine.
        foreach (Gap gap in h.ConnectedGaps)
        {
            if (!gap.IsHorizontal || gap.ConnectedDoor == null || !SupportsDoorway(gap)) { continue; }
            Vector2 g = gap.WorldPosition - (h.Submarine?.Position ?? Vector2.Zero);
            float y = g.Y - gap.Rect.Height / 2f + Math.Min(stand, gap.Rect.Height * 0.65f);
            Band(new(g.X - 36, y), new(g.X + 36, y), 12);
        }
        if (!h.ShouldBeSaved && h.ConnectedGaps.Count > 0)
        {
            // DockingPort generates temporary hulls whose floor bodies belong to the port.
            Band(new(r.Left, bottom + stand), new(r.Right, bottom + stand), 12);
        }
        previewFree = captureDryPreview ? ClearSupportedArea(solid) : null;
        if (wetRoom)
        {
            if (h.WaterPercentage > 99) { allowed.AddRange(domain); }
            else { allowed.Add(MeshMath.Box(r.X, bottom, r.Right, Math.Min(r.Y, h.Surface + Math.Max(8, agent.Top)))); }
        }
        var free = ClearSupportedArea(solid);
        if (swimSolids == null) { return free; }
        float waterline = h.WaterPercentage > 99 ? r.Y : Math.Min(r.Y, h.Surface + Math.Max(8, agent.Top));
        var wet = new Paths64 { MeshMath.Box(r.Left, bottom, r.Right, waterline) };
        var dry = Clipper.Difference(free, wet, FillRule.NonZero);
        var swim = Clipper.Intersect(ClearSupportedArea(swimSolids), wet, FillRule.NonZero);
        dry.AddRange(swim);
        return dry;

        Paths64 ClearSupportedArea(Paths64 obstacles)
        {
            var supported = Clipper.Intersect(domain, Clipper.Union(allowed, FillRule.NonZero), FillRule.NonZero);
            return Clipper.Difference(supported, obstacles, FillRule.NonZero);
        }

        bool SupportsDoorway(Gap gap) => RequiresDockingAccess
            ? NavigationWorld.DockingOpening(gap,0,agent) : NavigationWorld.Usable(gap,0,agent);
    }

    internal static int TerrainSearchDepth(AgentShape agent) =>
        2 + (int)Math.Ceiling(Math.Max(agent.High.Length(), agent.Low.Length()) / RegionKey.TileSize);

    private sealed class TerrainContours
    {
        private readonly ((int,int,int,int) Bounds,Path64? Path)[] entries = new ((int,int,int,int),Path64?)[4];
        private int replace;
        internal Path64 For(VoronoiCell cell, AgentShape shape)
        {
            var bounds = (shape.Left,shape.Bottom,shape.Right,shape.Top);
            foreach (var entry in entries)
            { if (entry.Path != null && entry.Bounds == bounds) { return entry.Path; } }
            var path = MeshMath.Expand(cell.BodyVertices,shape.Low,shape.High);
            entries[replace] = (bounds,path);
            replace = (replace + 1) % entries.Length;
            return path;
        }
    }
    private static readonly ConditionalWeakTable<VoronoiCell,TerrainContours> staticContours = new();

    private static Paths64 Outdoors(RegionKey key, AgentShape agent)
    {
        Level? level = Level.Loaded;
        int size = RegionKey.TileSize;
        float x = key.X * size, y = key.Y * size;
        if (level != null && !NavigationWorld.Instance.InLevelSeaBounds(key, level)) { return []; }
        var domain = new Paths64 {MeshMath.Box(x,level==null ? y : Math.Max(y,level.BottomPos-agent.Bottom),
            x+size,level==null ? y+size : Math.Min(y+size,level.Size.Y-agent.Top))};
        var blocked = new Paths64();
        if (level != null)
        {
            int depth = TerrainSearchDepth(agent);
            Vector2 center = new(x + size / 2, y + size / 2);
            float margin = size / 2f + Math.Max(Math.Max(-agent.Left,agent.Right),Math.Max(-agent.Bottom,agent.Top)) + 1;
            foreach (var cell in level.GetCells(center, depth).Distinct())
            {
                if (cell.Body is not { Enabled:true, BodyType:BodyType.Static } || cell.IsDestructible ||
                    NavigationWorld.Instance.IsMovingSurface(cell.Body) || cell.BodyVertices is not { Count: >= 3 }) { continue; }
                if (!cell.IsPointInsideAABB(center, margin)) { continue; }
                var contour = cell.Body.BodyType == BodyType.Static && cell.Translation == Vector2.Zero
                    ? staticContours.GetOrCreateValue(cell).For(cell,agent)
                    : MeshMath.Expand(cell.BodyVertices.Select(v => v + cell.Translation), agent.Low, agent.High);
                blocked.Add(contour);
            }
        }
        ExteriorObstacles.AddTo(blocked, key, agent);
        return blocked.Count == 0 ? domain : Clipper.Difference(domain, blocked, FillRule.NonZero);
    }
}
