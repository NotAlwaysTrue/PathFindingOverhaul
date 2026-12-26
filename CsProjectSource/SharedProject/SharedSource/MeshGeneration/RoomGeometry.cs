using Barotrauma;
using Barotrauma.Items.Components;
using Clipper2Lib;
using FarseerPhysics;
using FarseerPhysics.Collision.Shapes;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class Region
{
    // Shared by every height in this room. All supports are physical local surfaces.
    private sealed partial class RoomGeometry(Rectangle bounds, float? water)
    {
        internal readonly Rectangle Bounds = bounds;
        internal Paths64? Domain;
        internal readonly float? Water = water;
        internal readonly Paths64 Solid = [], Ladders = [];
        internal readonly List<(Portal Line, Structure? Stair, Structure? Platform, float MaxY)> Supports = [];
        internal int PhysicalCount;
        internal List<Portal>? FloorSteps;
        internal bool SlantedCeiling;
    }

    private RoomGeometry CaptureRoom(Hull h, float? water, Action<Portal, ushort>? rejected = null, Action<Portal, ushort>? exposed = null)
    {
        var r = h.Rect;
        float bottom = r.Y - r.Height;
        var room = new RoomGeometry(r,water);
        var candidates = new List<(Portal Edge, Structure? Platform, ushort Owner, FloorSource? Source)>();
        var treads = new List<(Structure Stair,Portal Surface)>();
        // Capture once, including floors below a Hull seam and the ends of split staircases.
        const float margin = 384;
        foreach (var ladder in Ladder.List)
        {
            var item = ladder.Item;
            if (item.IsHidden || item.NonInteractable || item.Submarine != h.Submarine || !Near(r, item.Rect, 32)) { continue; }
            Ladders.Add(ladder);
            room.Ladders.Add(MeshMath.Box(item.Position.X - 10, item.Rect.Y - item.Rect.Height - 20, item.Position.X + 10, item.Rect.Y + 30));
        }
        if (h.Submarine != null)
        {
            foreach (var stair in NavigationWorld.Instance.StairsFor(h.Submarine))
            {
                if (stair.IsDisabled || !Near(r,stair.Rect,margin)) { continue; }
                foreach (var tread in StairTreads(stair)) { treads.Add((stair,tread)); }
            }
        }
        void AddSolid(Path64 contour, SelectiveColliderComponent? selective = null, bool wall = false, Item? breakable = null)
        {
            AddObstacle(contour,selective,wall,breakable);
            if (selective == null && breakable == null) { room.Solid.Add(contour); }
        }
        void AddFloorEdges(Vector2[] vertices, ushort owner, Structure? platform = null, FloorSource? source = null)
        {
            for (int i = 0; i < vertices.Length; i++)
            {
                if (!WalkableEdge(vertices,i,out var edge)) { continue; }
                candidates.Add((edge,platform,owner,source));
            }
        }
        foreach (var wall in Structure.WallList)
        {
            if (wall.Submarine != h.Submarine || !wall.HasBody || wall.StairDirection != Direction.None ||
                !Near(r,wall.Rect,margin)) { continue; }
            foreach (var (body,poly) in MeshMath.SolidPolygons(wall))
            {
                var vertices = MeshMath.WorldVertices(body,poly);
                AddFloorEdges(vertices,wall.ID,wall.IsPlatform ? wall : null);
                if (!wall.IsPlatform)
                {
                    AddSolid(MeshMath.Expand(vertices,Vector2.Zero,Vector2.Zero),wall:true);
                    room.SlantedCeiling |= HasIncline(vertices);
                }
            }
        }
        foreach (var item in Item.ItemList)
        {
            if (item.Removed || item.Submarine != h.Submarine || item.ParentInventory != null || !Near(r,item.Rect,128)) { continue; }
            if (item.GetComponent<Door>() is Door door)
            {
                // Passage traversal handles operable doors. Their horizontal bodies can
                // still support a walker without sealing the passage in the baked mesh.
                var gap = door.linkedGap ?? item.linkedTo.OfType<Gap>().FirstOrDefault();
                // A deep overlap can put both of the game's gap probes in
                // the same hull. A locked door then has no gate on the seam.
                bool barrier = gap is { IsRoomToRoom:true } && gap.linkedTo[0] == gap.linkedTo[1] &&
                    !door.CanBeTraversed && (door.Impassable || door.OpeningSpeed <= 0 || item.NonInteractable);
                if (barrier)
                {
                    var closed = item.Rect;
                    AddSolid(MeshMath.Box(closed.Left,closed.Y-closed.Height,closed.Right,closed.Y));
                }
                AddBody(item,door.Body?.FarseerBody,solid:gap != null && !SupportsDoorway(gap),floor:door.IsHorizontal);
                continue;
            }
            var selective = item.GetComponent<SelectiveColliderComponent>();
            if (selective != null)
            {
                switches.Add((selective, selective.ColliderEnabled));
                AddBody(item,selective.collider?.FarseerBody,selective);
            }
            if (item.body?.FarseerBody is { BodyType: BodyType.Static, Enabled: true } body &&
                body != selective?.collider?.FarseerBody) { AddBody(item,body); }
        }
        void AddBody(Item item, Body? body, SelectiveColliderComponent? selective = null, bool solid = true, bool floor = true)
        {
            if (body == null || !solid && !floor) { return; }
            var breakable = solid && item.Prefab.DamagedByRepairTools && WallApproach.ClearsOnBreak(item,body,selective) ? item : null;
            // At round preparation the component may not have run its first
            // Update yet. Bake the transform it will use in the item's frame.
            Vector2 WorldPoint(Vector2 point) => selective == null ? body.GetWorldPoint(point) :
                selective.Item.SimPosition + Vector2.Transform(point,Matrix.CreateRotationZ(selective.Item.Rotation));
            foreach (var fixture in body.FixtureList)
            {
                if ((fixture.CollidesWith & Physics.CollisionCharacter) == 0) { continue; }
                IEnumerable<Vector2> points;
                if (fixture.Shape is PolygonShape polygon)
                {
                    var vertices = polygon.Vertices.Select(v => ConvertUnits.ToDisplayUnits(WorldPoint(v))).ToArray();
                    if (floor && FloorSource.Contact(fixture))
                    {
                        AddFloorEdges(vertices,item.ID,source:new(item,fixture,selective));
                    }
                    points = vertices;
                }
                else if (fixture.Shape is CircleShape circle)
                {
                    var center = ConvertUnits.ToDisplayUnits(WorldPoint(circle.Position));
                    float radius = ConvertUnits.ToDisplayUnits(circle.Radius) / MathF.Cos(MathF.PI / 16);
                    points = Enumerable.Range(0, 16).Select(i => center + radius * new Vector2(MathF.Cos(i * MathF.Tau / 16), MathF.Sin(i * MathF.Tau / 16)));
                }
                else { continue; }
                if (solid && !fixture.IsSensor)
                { AddSolid(MeshMath.Expand(points,Vector2.Zero,Vector2.Zero),selective,breakable:breakable); }
            }
        }
        // Cut on the physical edge, before raising it or building any synthetic
        // connections. Selective colliders are deliberately absent from Solid.
        var blockers = room.Solid.Select(path => (path,Clipper.GetBounds(path))).ToArray();
        // Endpoints were snapped to whole display units. Keep the upper of
        // coincident edges within that tolerance, with a separate key per
        // one-way platform. The diagnostic replay still observes each owner.
        var seen = new Dictionary<(float Left,float Right,Structure? Platform,FloorSource? Source),int>();
        void Register(Portal run, Structure? platform, FloorSource? source)
        {
            var key = (run.A.X,run.B.X,platform,source);
            if (seen.TryGetValue(key,out int index))
            {
                var prior = room.Supports[index].Line;
                if (Math.Abs(prior.A.Y-run.A.Y) <= 1 && Math.Abs(prior.B.Y-run.B.Y) <= 1)
                {
                    if (run.Middle.Y > prior.Middle.Y)
                    {
                        room.Supports[index] = (run,null,platform,float.PositiveInfinity);
                    }
                    return;
                }
            }
            seen[key] = room.Supports.Count;
            room.Require(room.Supports.Count,source);
            room.Supports.Add((run,null,platform,float.PositiveInfinity));
        }
        foreach (var (edge,platform,owner,source) in candidates)
        {
            if (edge.A.X > r.Right+MaxHorizontalSeamGap || edge.B.X < r.Left-MaxHorizontalSeamGap ||
                Math.Min(edge.A.Y,edge.B.Y) > r.Y+MaxHorizontalSeamGap) { continue; }
            // Most deck sections have no overlapping solid above them.
            bool overlap = false;
            foreach (var (_,box) in blockers)
            {
                if (box.left >= edge.B.X || box.right <= edge.A.X ||
                    box.bottom <= Math.Min(edge.A.Y,edge.B.Y)+1 || box.top > Math.Max(edge.A.Y,edge.B.Y)+1) { continue; }
                overlap = true;
                break;
            }
            if (!overlap) { Register(edge,platform,source); exposed?.Invoke(edge,owner); continue; }
            var bounds = new Portal(edge.A + Vector2.UnitY,edge.B + Vector2.UnitY);
            var pieces = ExposedEdges([[MeshMath.Pt(bounds.A),MeshMath.Pt(bounds.B)]],blockers);
            float x = edge.A.X;
            foreach (var path in pieces.OrderBy(p => Math.Min(p[0].X,p[^1].X)))
            {
                var a = MeshMath.Vec(path[0]) - Vector2.UnitY;
                var b = MeshMath.Vec(path[^1]) - Vector2.UnitY;
                if (a.X > b.X) { (a,b) = (b,a); }
                if (a.X >= b.X) { continue; }
                if (rejected != null && a.X > x) { rejected(Slice(edge,x,a.X),owner); }
                x = b.X;
                Register(new(a,b),platform,source);
                exposed?.Invoke(new(a,b),owner);
            }
            if (rejected != null && x < edge.B.X) { rejected(Slice(edge,x,edge.B.X),owner); }
        }
        // Synthetic supports must never become inputs to later seams or landings.
        room.PhysicalCount = room.Supports.Count;
        // A ladder can end over a steep hull bevel, just short of the flat
        // deck. Allow a short step at the foot only.
        // The normal solid clipping and swept clearance still apply.
        foreach (var ladder in Ladders)
        {
            var item = ladder.Item;
            float x = item.Position.X;
            float foot = item.Rect.Y - item.Rect.Height;
            for (int i=0; i<room.PhysicalCount; i++)
            {
                var floor = room.Supports[i].Line;
                if (x >= floor.A.X && x <= floor.B.X) { continue; }
                var edge = x < floor.A.X ? floor.A : floor.B;
                if (Math.Abs(edge.X - x) > 32 || Math.Abs(edge.Y - foot) > 32) { continue; }
                room.Require(room.Supports.Count,room.Source(i));
                room.Supports.Add((new(new(Math.Min(x,edge.X),edge.Y),new(Math.Max(x,edge.X),edge.Y)),
                    null,null,item.Rect.Y));
            }
        }
        // Adjacent deck sections can have a small lip or a narrow break between
        // their fixtures. Join their standing bands over one step; clipping below
        // still removes the character footprint wherever a solid wall intervenes.
        for (int i=0; i<room.PhysicalCount; i++)
        {
            var leftFloor = room.Supports[i].Line;
            for (int j=0; j<room.PhysicalCount; j++)
            {
                var rightFloor = room.Supports[j].Line;
                if (rightFloor.B.X <= leftFloor.B.X || rightFloor.A.X <= leftFloor.A.X) { continue; }
                float gap = rightFloor.A.X - leftFloor.B.X;
                if (gap is < -32 or > MaxHorizontalSeamGap) { continue; }
                var from = leftFloor.B;
                var to = rightFloor.A;
                float rise = Math.Abs(to.Y-from.Y);
                if (rise > MaxFloorStep || gap <= 0 && rise < 1) { continue; }
                // A centered seam runs inside the upper slab. SupportedRuns then
                // clips it short of the landing. Finish at the lip instead, with
                // the entire transition on the exposed side of the lower deck.
                if (gap == 0 && leftFloor.A.Y == from.Y && rightFloor.B.Y == to.Y &&
                    room.Supports[i].Platform == null && room.Supports[j].Platform == null &&
                    room.Source(i) == null && room.Source(j) == null)
                {
                    if (from.Y < to.Y) { from.X = Math.Max(leftFloor.A.X,from.X-32); }
                    else { to.X = Math.Min(rightFloor.B.X,to.X+32); }
                    var step = new Portal(from,to);
                    (room.FloorSteps ??= []).Add(step);
                    room.Supports.Add((step,null,null,float.PositiveInfinity));
                    continue;
                }
                if (rise > 32) { continue; }
                // At the crest of a bevel, insetting the endpoints lowers the
                // seam into the slab. Join the exposed tips instead and keep
                // the usual support and collider sweeps.
                bool crest = gap > 0 && rise <= WalkBandHalfHeight &&
                    (leftFloor.A.Y < from.Y || rightFloor.B.Y < to.Y);
                if (!crest)
                {
                    from = Vector2.Lerp(from,leftFloor.A,Math.Min(1,16 / (leftFloor.B.X-leftFloor.A.X)));
                    to = Vector2.Lerp(to,rightFloor.B,Math.Min(1,16 / (rightFloor.B.X-rightFloor.A.X)));
                }
                room.Require(room.Supports.Count,room.Source(i),room.Source(j));
                room.Supports.Add((new(from,to),null,null,float.PositiveInfinity));
            }
        }
        foreach (var (stair,surface) in treads)
        {
            void Run(Vector2 a, Vector2 b, FloorSource? source = null)
            {
                if (a.X > b.X) { (a,b) = (b,a); }
                room.Require(room.Supports.Count,source);
                room.Supports.Add((new(a,b),stair,null,float.PositiveInfinity));
            }
            // A thin Hull can divide a tall stairwell halfway up a flight.
            // Keep the character center on the same slope on both sides.
            Run(surface.A,surface.B);
            // A short step can separate the physical ramp from its landing, or
            // both surfaces can overlap horizontally. Clip against solids below.
            foreach (var (end,side) in new[]{(surface.A,-1),(surface.B,1)})
            {
                for (int i=0; i<room.PhysicalCount; i++)
                {
                    var floor = room.Supports[i].Line;
                    float x = Math.Clamp(end.X + side * 32, floor.A.X, floor.B.X);
                    float dx = (x-end.X)*side;
                    if (dx < 0 || dx > 48) { continue; }
                    var landing = Vector2.Lerp(floor.A,floor.B,(x-floor.A.X)/(floor.B.X-floor.A.X));
                    if (Math.Abs(landing.Y-end.Y) > 32) { continue; }
                    // Start inside the tread so a flush vertical joint gets area on both sides.
                    var inner = Vector2.Lerp(end,side < 0 ? surface.B : surface.A,Math.Min(0.5f,16/(surface.B.X-surface.A.X)));
                    Run(inner,landing,room.Source(i));
                }
            }
        }
        // A door sill and the thin docking hull can have their supporting fixture in the other submarine.
        foreach (Gap gap in h.ConnectedGaps)
        {
            if (!gap.IsHorizontal || gap.ConnectedDoor == null || !SupportsDoorway(gap)) { continue; }
            Vector2 g = gap.WorldPosition - (h.Submarine?.Position ?? Vector2.Zero);
            float y = g.Y - gap.Rect.Height / 2f;
            room.Supports.Add((new(new(g.X - 36,y),new(g.X + 36,y)),null,null,float.PositiveInfinity));
        }
        if (!h.ShouldBeSaved && h.ConnectedGaps.Count > 0)
        {
            // DockingPort generates temporary hulls whose floor bodies belong to the port.
            room.Supports.Add((new(new(r.Left,bottom),new(r.Right,bottom)),null,null,float.PositiveInfinity));
        }
        return room;

        bool SupportsDoorway(Gap gap) => RequiresDockingAccess || NavigationWorld.HiddenInteriorDoor(gap)
            ? NavigationWorld.DockingOpening(gap,0,default) : NavigationWorld.Usable(gap,0);
    }

    private Paths64 Indoor(RoomGeometry room, Dictionary<NavTag, Paths64> layers)
    {
        var r = room.Bounds;
        float bottom = r.Y - r.Height;
        var domain = room.Domain ?? new Paths64 { MeshMath.Box(r.X,bottom,r.Right,r.Y) };
        if (domain.Count == 0) { return []; }
        var allowed = new Paths64(room.Ladders);
        var rise = Vector2.UnitY * WalkOffset;
        var runs = new List<Portal>();
        var cuts = new List<(float Start,float End)>();
        for (int i=0; i<room.Supports.Count; i++)
        {
            var (line,stair,platform,maxY) = room.Supports[i];
            if (line.B.X <= line.A.X) { continue; }
            if (stair == null) { SupportedRuns(line,runs,cuts,WalkOffset); }
            else { runs.Clear(); runs.Add(line); }
            foreach (var segment in runs) { AddBand(segment,stair,platform,maxY,i); }
            if (i < room.PhysicalCount && platform == null && (line.A.Y != line.B.Y || room.SlantedCeiling))
            { AddRestrictedRamp(line,room,runs,cuts,allowed,layers,i); }
        }
        void AddBand(Portal segment, Structure? stair, Structure? platform, float maxY, int index)
        {
            var run = segment.Offset(rise);
            var a = run.A;
            var b = run.B;
            if (b.X <= a.X || a.Y > maxY) { return; }
            if (stair != null) { StairRuns.Add((stair,run.Offset(bakeOffset))); }
            if (platform != null) { (Platforms ??= []).Add((run.Offset(bakeOffset),platform)); }
            float halfHeight = stair == null ? WalkBandHalfHeight : StairHalfHeight;
            if (Math.Min(a.Y,b.Y) - halfHeight >= r.Y || Math.Max(a.Y,b.Y) + halfHeight <= bottom) { return; }
            var tag = NavTag.Walk | (stair != null ? NavTag.Stairs :
                platform != null ? NavTag.Platform : NavTag.Floor);
            AddWalkBand(WalkBand(run,stair != null),tag,room,index,allowed,layers);
        }
        if (room.Ladders.Count > 0) { layers.Add(NavTag.Climb,room.Ladders); }
        if (room.Water is float surface)
        {
            var wet = MeshMath.Box(r.X,bottom,r.Right,surface);
            layers.Add(NavTag.Swim,[wet]);
            allowed.Add(wet);
        }
        var supported = Clipper.Intersect(domain,Clipper.Union(allowed,FillRule.NonZero),FillRule.NonZero);
        return Clipper.Difference(supported,room.Solid,FillRule.NonZero);
    }
}
