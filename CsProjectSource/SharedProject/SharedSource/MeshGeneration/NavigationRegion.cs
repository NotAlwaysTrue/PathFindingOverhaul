using Barotrauma;
using Barotrauma.Items.Components;
using Clipper2Lib;
using FarseerPhysics;
using FarseerPhysics.Collision.Shapes;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;
using Voronoi2;
using System.Runtime.CompilerServices;

namespace PathFindingOverhaul;

internal readonly record struct CrouchClearance(int HalfWidth, int HalfHeight, int HeightFromFloor)
{
    internal static CrouchClearance FromSize(float width, float height, float floorClearance) =>
        new((int)MathF.Ceiling(width / 2), (int)MathF.Ceiling(height / 2),
            AgentShape.CenterHeight(floorClearance,0,height));
}

internal readonly record struct AgentShape(int Left, int Bottom, int Right, int Top, bool Character, Submarine? Vessel,
    Identifier Species = default, bool Carried = false, bool Walk = true, bool Climb = true, Character? Actor = null,
    CrouchClearance Crouch = default, bool Crouches = false, Point GroundedHalfSize = default, int StandingOffset = 0)
{
    // Only the live crew search may price a passage after cutting a door.
    internal bool PlanStackCuts { get; init; }
    internal int WalkOffset => Crouches ? Crouch.HeightFromFloor : StandingOffset;

    // Use the controller's resting angle, never the live rotation while falling or swimming.
    // Height is the straight part of the capsule. Quantize only the final center to the mesh grid.
    internal static int CenterHeight(float clearance, float radius, float height, float angle = 0) =>
        Math.Max(1, (int)MathF.Round(clearance + radius + MathF.Abs(MathF.Cos(angle)) * height * 0.5f,
            MidpointRounding.AwayFromZero));

    internal static int StandingHeight(AnimController anim)
    {
        float angle = anim is FishAnimController { CurrentGroundedParams: { } grounded }
            ? grounded.ColliderStandAngleInRadians : 0;
        var main = anim.TryGetCollider(0,out var primary) && primary != null ? primary : anim.Collider;
        return CenterHeight(ConvertUnits.ToDisplayUnits(anim.ColliderHeightFromFloor),
            ConvertUnits.ToDisplayUnits(main.Radius), ConvertUnits.ToDisplayUnits(main.Height), angle);
    }

    internal bool CanCrouch => Crouch.HeightFromFloor > 0 && Crouch.HalfHeight < Top && !Carried;
    internal Vector2 Low => Crouches ? new(-Crouch.HalfWidth,-Crouch.HalfHeight) : new(Left,Bottom);
    internal Vector2 High => Crouches ? new(Crouch.HalfWidth,Crouch.HalfHeight) : new(Right,Top);

    // A flooded deck still uses its baked walking band. A long fish that turns
    // into its swim direction presents its broad side along that band, just
    // as it does on land. Keep the full length in the horizontal sweep.
    internal bool SwimsAlongDeck => GroundedHalfSize.X > GroundedHalfSize.Y &&
        Actor?.AnimController is FishAnimController { InWater: true, CurrentSwimParams.RotateTowardsMovement: true };

    internal bool UsesGroundedOpening(Gap gap, float centerY)
    {
        if (!Walk || WalkOffset == 0 || !gap.IsHorizontal || !gap.IsRoomToRoom || gap.ConnectedWall != null)
        { return false; }
        foreach (var link in gap.linkedTo)
        {
            if (link is Hull { WaterVolume: > 0 } hull && hull.WorldSurface >= centerY) { return SwimsAlongDeck; }
        }
        return true;
    }

    internal int RequiredOpening(Gap gap) => Crouches
        ? 2 * (gap.IsHorizontal ? Crouch.HalfHeight : Crouch.HalfWidth)
        : GroundedHalfSize != default && gap.IsHorizontal && UsesGroundedOpening(gap,NavigationWorld.PlannedOpening(gap,this).CenterY(gap))
            ? GroundedHalfSize.Y * 2 : gap.IsHorizontal ? Top - Bottom : Right - Left;
    internal static AgentShape ForVessel(Submarine sub)
    {
        // Docked borders are relative to the controlled vessel's origin.
        var bounds = sub.GetDockedBorders();
        return new(bounds.Left, bounds.Y - bounds.Height, bounds.Right, bounds.Y, false, sub);
    }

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
            Walk = actor.AnimController.CanWalk, Climb = actor.CanClimb, Actor = actor,
            StandingOffset = actor.AnimController.CanWalk ? StandingHeight(actor.AnimController) : 0
        };
        if (shape.Walk && actor.AnimController is FishAnimController { CurrentGroundedParams: { } grounded })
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
        return Swimmer(size.X,size.Y) with { StandingOffset = CenterHeight(
            collider.Ragdoll.ColliderHeightFromFloor * collider.Ragdoll.JointScale,
            collider.Radius * scale, collider.Height * scale) };
    }
}

internal readonly record struct RegionKey(Hull? Hull, int X, int Y,Submarine? Exterior = null, MovingSurface? Surface = null)
{
    internal Submarine? Frame => Hull?.Submarine ?? Exterior;
    internal Vector2 WorldCenter => Hull?.WorldPosition ?? Exterior?.WorldPosition ?? Surface?.Center ??
        new Vector2((X + 0.5f) * TileSize, (Y + 0.5f) * TileSize);
    internal bool RequiresDockingAccess => Hull?.Submarine?.Info.Type is SubmarineType.Player or SubmarineType.AIControlled;
    internal bool IsShell => Exterior != null || Surface != null;
    internal bool IsOcean => Hull == null && !IsShell;
    internal static RegionKey Shell(Submarine sub) => new(null,0,0,sub);
    internal const int TileSize = Level.GridCellSize;
    internal static RegionKey Room(Hull h) => new(h, 0, 0);
    internal static RegionKey Ocean(Vector2 p) => new(null, (int)Math.Floor(p.X / TileSize), (int)Math.Floor(p.Y / TileSize));
}

internal sealed partial class Region
{
    internal readonly RegionKey Key;
    internal readonly bool RequiresDockingAccess;
    internal bool HasOpenSeam;
    internal HashSet<Face>? IncomingFaces;
    internal readonly List<Face> RawFaces = new();
    internal readonly List<FaceIsland> Islands = new();
#if DEBUG
    // Only the diagnostic probes inspect the union of baked profiles.
    internal long ReachabilityVersion = -1;
    internal List<Face> Faces => ReachabilityVersion < 0 ? RawFaces :
        Islands.Where(i => i.Reachable).SelectMany(i => i.Faces).ToList();
#endif
    internal IReadOnlyList<(SelectiveColliderComponent Component, bool Enabled)> Switches => switches;
    internal readonly List<(Face Face, Portal Edge)> Boundary = new();
    internal readonly List<Ladder> Ladders;
    internal readonly Dictionary<Gap,PassageAnchor> Passages = new();
    internal readonly Dictionary<Gap,NavigationWorld.PassageBand[]> Openings = new();
    internal bool PassagesPrepared;
    internal readonly List<(Structure Stair, Portal Segment)> StairRuns = new();
    internal List<(Portal Span, Structure Floor)>? ExteriorFloors;
    [ThreadStatic] private static List<(float Start, float End)>? walkIntervals;
    private readonly List<(SelectiveColliderComponent Component, bool Enabled)> switches;
    internal static bool SameSwitch(bool saved,bool enabled,bool removed) => !removed && saved == enabled;
    internal static bool SamePose(Vector2 previous,Vector2 current,Vector2 delta,float rotation,float actual,bool active) =>
        active && rotation == actual && Vector2.DistanceSquared(current - previous,delta) <= 0.01f;
    internal float Rotation => Key.Surface?.Body.Rotation ?? 0;
    internal bool Active => !Obsolete && Key.Hull?.Removed != true && Key.Surface?.Active != false;
    internal bool[] CaptureSwitches() => switches.Select(s => s.Component.ColliderEnabled).ToArray();
    internal bool MatchSwitches(bool[] state)
    {
        if (state.Length != switches.Count) { return false; }
        for (int i = 0; i < state.Length; i++)
        {
            var component = switches[i].Component;
            if (!SameSwitch(state[i],component.ColliderEnabled,component.Item.Removed)) { return false; }
        }
        return true;
    }

    internal bool SwitchesChanged => switches.Any(s => s.Component.Item.Removed || s.Component.ColliderEnabled != s.Enabled);
    internal bool Obsolete;
    internal readonly bool FixedRoom;
    private readonly Vector2 bakeOffset;
#if CLIENT
    internal Vector2 BakeOffset => bakeOffset;
#endif
    internal Vector2 Offset => FixedRoom ? Vector2.Zero : Key.Frame?.Position ?? Key.Surface?.Position ?? Vector2.Zero;
    internal Vector2 ToWorld(Vector2 point) => Key.Surface?.ToWorld(point) ?? point+Offset;
    internal Vector2 ToLocal(Vector2 point) => Key.Surface?.ToLocal(point) ?? point-Offset;

    internal Region(RegionKey key, AgentShape shape, bool empty = false, bool includeWater = true, Region? source = null,
        RoomPartition? partition = null)
    {
        Key = key;
        RequiresDockingAccess = key.RequiresDockingAccess;
        Ladders = source?.Ladders ?? [];
        switches = source?.switches ?? [];
        if (empty) { return; }
        FixedRoom = source?.FixedRoom ?? (key.Hull != null && ExteriorObstacles.IsFixedScene(key.Frame));
        bakeOffset = source?.bakeOffset ?? (FixedRoom ? key.Frame!.Position : Vector2.Zero);
        var open = new Dictionary<(Point64, Point64), (Face, Portal)>();
        Paths64? claimed = null;
        int scale = 1;
        if (key.Hull is Hull h)
        {
            WalkOffset = shape.WalkOffset;
            HeightVariant = source != null;
            if (source == null)
            {
                float? water = includeWater && h.WaterVolume > 0
                    ? h.WaterPercentage > 99 ? h.Rect.Y : Math.Min(h.Rect.Y,h.Surface + 8) : null;
                roomGeometry = CaptureRoom(h,water);
                roomGeometry.Domain = partition?.Domain(h);
            }
            else
            {
                roomGeometry = source.roomGeometry!;
                obstacles = source.obstacles;
            }
            var layers = new Dictionary<NavTag, Paths64>();
            var free = Indoor(roomGeometry,layers);
            AddLayers(free,NavTag.None,layers);
            floorMasks = null;
            fixedBands = null;
        }
        else if (key.Exterior is Submarine sub)
        {
            // All characters share the shell. Use the same reference height as
            // the initial room mesh, even for a zero-size swimming profile.
            WalkOffset = shape.WalkOffset > 0 ? shape.WalkOffset : NavigationWorld.Instance.CrewShape.StandingOffset;
            var free = ExteriorObstacles.Shell(sub,shape,this,out var solids);
            AddLayers(free,NavTag.Swim | NavTag.Exterior,ExteriorLayers(sub,solids,free));
        }
        else if (key.Surface is MovingSurface surface)
        { AddTriangles(surface.Shell(shape,this),NavTag.Swim | NavTag.Terrain); }
        else { AddTriangles(Outdoors(key,shape),NavTag.Swim | NavTag.Sea); }

        void AddLayers(Paths64 free, NavTag baseTags, Dictionary<NavTag, Paths64> layers)
        {
            if (free.Count == 0) { return; }
            if (layers.Count == 0) { AddTriangles(free,baseTags); return; }
            // Cuts across long diagonal hull edges need subpixel intersections.
            // Scale after subtracting obstacles so the original outline is unchanged.
            if (Key.Exterior != null)
            {
                scale = 256;
                free = Clipper.ScalePaths(free,scale);
                foreach (var (tag,mask) in layers) { layers[tag] = Clipper.ScalePaths(mask,scale); }
            }
            // Each patch has a uniform set of tags. Split only at tag changes,
            // never at every individual fixture or internal triangle edge.
            var masks = layers.ToArray();
            var floorBounds = floorMasks?.Select(pair => (pair.Key,pair.Value,Clipper.GetBounds(pair.Value))).ToArray();
            Partition(free,baseTags,0);
            void Partition(Paths64 area, NavTag tags, int index)
            {
                if (area.Count == 0) { return; }
                if (index == masks.Length) { SplitFloors(area,tags,floorBounds,AddTriangles); return; }
                var (tag,mask) = masks[index];
                if (tags == NavTag.None && index == masks.Length - 1)
                {
                    // Only rooms derive their free space from the union of the masks.
                    SplitFloors(area,tag,floorBounds,AddTriangles);
                    return;
                }
                Partition(Clipper.Intersect(area,mask,FillRule.NonZero),tags | tag,index+1);
                Partition(Clipper.Difference(area,mask,FillRule.NonZero),tags,index+1);
            }
            // A tag boundary can split only one side of a shared edge.
            var seams = open.Values.ToArray();
            for (int i=0;i<seams.Length;i++)
                for (int j=i+1;j<seams.Length;j++)
                {
                    var (a,ea)=seams[i]; var (b,eb)=seams[j];
                    if ((a.Tags != b.Tags || a.Floor != b.Floor) && Vector2.Dot(ea.B-ea.A,eb.B-eb.A)<0 &&
                        MeshMath.Overlap(ea,eb,out var overlap))
                    { a.Neighbors.Add((b,overlap)); b.Neighbors.Add((a,new(overlap.B,overlap.A))); }
                }
        }
        void AddTriangles(Paths64 area,NavTag tags, FloorCondition[]? floor = null)
        {
            if (area.Count == 0) { return; }
            // Independently rounded tag and floor cuts can leave a thin strip
            // in two patches. Subtract previously emitted patches at subpixel
            // precision so the cut itself does not round back into a neighbor.
            if (key.Hull != null)
            {
                scale = 128;
                area = Clipper.ScalePaths(area,scale);
                if (claimed != null) { area = Clipper.Difference(area,claimed,FillRule.NonZero); }
                if (area.Count == 0) { return; }
                (claimed ??= []).AddRange(area);
            }
            Clipper.Triangulate(area,out var triangles);
            foreach (var t in triangles)
            {
                var face = new Face(this, MeshMath.Vec(t[0])/scale+bakeOffset, MeshMath.Vec(t[1])/scale+bakeOffset,
                    MeshMath.Vec(t[2])/scale+bakeOffset,tags) { Floor = floor };
                RawFaces.Add(face);
                if (floor != null) { (ItemFloors ??= []).Add(face); }
                for (int i = 0; i < 3; i++)
                {
                    var edge = new Portal(face.Vertices[i], face.Vertices[(i + 1) % 3]);
                    var a = MeshMath.Pt(edge.A * scale); var b = MeshMath.Pt(edge.B * scale);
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
                    if (neighbor.Face.Island != null) { continue; }
                    // Shell reachability follows contacts at the outer perimeter.
                    // Every exterior face permits swimming across support seams.
                    if (key.Exterior == null && neighbor.Face.Movement != current.Movement) { continue; }
                    neighbor.Face.Island = island;
                    stack.Push(neighbor.Face);
                }
            }
        }
    }

#if DEBUG
    // The reflection probes can also request the filtered mesh.
    internal (Face? Face, Vector2 Point) Project(Vector2 world, float maxDistance, Func<Face, Vector2, bool>? allowed = null,
        Func<Vector2, float>? preference = null, bool raw = true)
#else
    internal (Face? Face, Vector2 Point) Project(Vector2 world, float maxDistance, Func<Face, Vector2, bool>? allowed = null)
#endif
    {
        Vector2 p = ToLocal(world), result = default;
        var faces = RawFaces;
#if DEBUG
        if (!raw && ReachabilityVersion >= 0)
        {
            if (RawFaces.Any(f => !f.Island.Reachable && Vector2.DistanceSquared(p, f.Closest(p)) < 0.001f))
            { return (null, default); }
            faces = Faces;
        }
#endif
        Face? best = null;
        float distance = float.PositiveInfinity;
        foreach (Face face in faces)
        {
            Vector2 q = face.Closest(p);
            float score = Vector2.DistanceSquared(p, q);
            if (score > maxDistance * maxDistance) { continue; }
            var projected = ToWorld(q);
#if DEBUG
            score += preference?.Invoke(projected) ?? 0;
#endif
            if (score > distance || allowed?.Invoke(face, projected) == false) { continue; }
            distance = score; result = projected; best = face;
            if (distance < 0.001f) { break; }
        }
        return (best, result);
    }

    internal Ladder? LadderAt(Vector2 local)
    {
        var p = local - bakeOffset;
        foreach (var ladder in Ladders)
        {
            var item = ladder.Item;
            if (item.Removed || item.IsHidden || item.NonInteractable) { continue; }
            var r = item.Rect;
            if (Key.Exterior is Submarine sub)
            {
                if (item.Submarine == sub && Math.Abs(p.X - item.Position.X) <= LadderHalfWidth &&
                    p.Y >= r.Y - r.Height && p.Y <= r.Y && OnExteriorFace(p,NavTag.Climb)) { return ladder; }
            }
            else if (Math.Abs(p.X - item.Position.X) <= Math.Max(12, r.Width / 2) &&
                p.Y >= r.Y - r.Height - 10 && p.Y <= r.Y + 30) { return ladder; }
        }
        return null;
    }

    internal const float WalkBandHalfHeight = 12;
    private const int LadderHalfWidth = 10;
    private const int StairHalfHeight = 14;
    private const float MaxHorizontalSeamGap = 48f;
    // Five editor cells. Standing humans can clear this without running.
    internal const float MaxFloorStep = 80;
    private const float MaxWalkSlopeDegrees = 55f;
    private static readonly float MinWalkNormalY = MathF.Cos(MathHelper.ToRadians(MaxWalkSlopeDegrees));
    internal readonly int WalkOffset;
    internal readonly bool HeightVariant;
    private readonly RoomGeometry? roomGeometry;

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

    internal bool OnFloorStep(Vector2 world)
    {
        if (roomGeometry?.FloorSteps is not { } steps) { return false; }
        var foot = ToLocal(world) - bakeOffset - Vector2.UnitY * WalkOffset;
        foreach (var (a,b) in steps)
        {
            if (foot.X < a.X-1 || foot.X > b.X+1) { continue; }
            float t = Math.Clamp((foot.X-a.X)/(b.X-a.X),0,1);
            if (Math.Abs(foot.Y-MathHelper.Lerp(a.Y,b.Y,t)) <= WalkBandHalfHeight+1) { return true; }
        }
        return false;
    }

    // A ladder can project a breach entry below the height at which the
    // controller can actually walk off it. Only count decks under the entry.
    internal float BreachCenterY(Vector2 entry, AgentShape shape)
    {
        if (roomGeometry == null || !shape.Walk || shape.WalkOffset <= 0 ||
            QueryPolicy.BelowWater(this,entry)) { return entry.Y; }
        var at = ToLocal(entry) - bakeOffset;
        float lift = 0;
        for (int i = 0; i < roomGeometry.PhysicalCount; i++)
        {
            var (line,_,platform,_) = roomGeometry.Supports[i];
            if (at.X < line.A.X || at.X > line.B.X || line.B.X <= line.A.X ||
                platform is { IsDisabled:true } or { Removed:true } ||
                roomGeometry.Condition(i)?.Carries(shape.Actor) == false) { continue; }
            float floor = MathHelper.Lerp(line.A.Y,line.B.Y,(at.X-line.A.X)/(line.B.X-line.A.X));
            if (floor <= at.Y) { lift = Math.Max(lift,floor + shape.WalkOffset - at.Y); }
        }
        return entry.Y + lift;
    }

    // Platform spans track the walking band. Recover the actual surface at the
    // collider in submarine coordinates. Climbers hang to one side of the ladder.
    internal float? LadderLanding(float colliderX, float exitY)
    {
        if (Platforms == null || Key.Hull == null) { return null; }
        float x = colliderX + bakeOffset.X;
        float best = WalkBandHalfHeight + 1;
        float? floor = null;
        foreach (var (span, platform) in Platforms)
        {
            if (platform.Removed || platform.IsDisabled || x < span.A.X || x > span.B.X) { continue; }
            float t = (x - span.A.X) / (span.B.X - span.A.X);
            float standingY = MathHelper.Lerp(span.A.Y,span.B.Y,t) - bakeOffset.Y;
            float distance = Math.Abs(standingY - exitY);
            if (distance > best) { continue; }
            best = distance;
            floor = standingY - WalkOffset;
        }
        return floor;
    }

    internal Structure? StairsAt(Vector2 local)
    {
        foreach (var (stair, segment) in StairRuns)
        {
            if (Key.Exterior is Submarine sub)
            {
                if (stair.Removed || stair.IsDisabled || stair.Submarine != sub ||
                    local.X < segment.A.X || local.X > segment.B.X) { continue; }
                float t = (local.X - segment.A.X) / (segment.B.X - segment.A.X);
                if (Math.Abs(local.Y - MathHelper.Lerp(segment.A.Y,segment.B.Y,t)) <= StairHalfHeight &&
                    OnExteriorFace(local,NavTag.Stairs)) { return stair; }
            }
            else if (Vector2.DistanceSquared(local, MeshMath.Closest(segment.A, segment.B, local)) < 24 * 24)
            { return stair; }
        }
        return null;
    }

    // A single ladder or stair can pass behind the hull and reappear on the other side.
    private bool OnExteriorFace(Vector2 local, NavTag tag)
    {
        foreach (var face in RawFaces)
        {
            if (face.Has(tag) && Vector2.DistanceSquared(local,face.Closest(local)) < 0.001f) { return true; }
        }
        return false;
    }

    internal static bool IsSteepAscent(RoutePoint from, RoutePoint to)
    {
        var delta = to.World - from.World;
        return delta.Y > Math.Abs(delta.X) && from.Gap == null && to.Gap == null &&
            from.Region == to.Region && from.Region.Key.Hull != null;
    }

    internal static bool IsDirectAscent(RoutePoint from, RoutePoint to, Character? actor = null) =>
        IsSteepAscent(from,to) && from.Region.CoversWalkingSegment(from.World, to.World,actor:actor);

    internal bool CoversWalkingSegment(Vector2 from, Vector2 to, bool useLadder = false, Character? actor = null)
    {
        var a = ToLocal(from);
        var b = ToLocal(to);
        bool Allows(Face face) => !face.Has(NavTag.Swim) &&
            (face.Has(NavTag.Walk) && face.Supported(actor) || useLadder && face.Has(NavTag.Climb));
        if (a == b) { return Project(from, 1, (face, _) => Allows(face)).Face != null; }
        var intervals = walkIntervals ??= new();
        intervals.Clear();
        foreach (var face in RawFaces)
        {
            if (Allows(face) && face.Clip(a, b, out float start, out float end))
            { intervals.Add((start, end)); }
        }
        // Path views round waypoint positions to integer coordinates.
        float endpointTolerance = Math.Min(1 / Vector2.Distance(a,b), 0.05f);
        return MeshMath.CoversSegment(intervals, endpointTolerance);
    }

    private static IEnumerable<Portal> StairTreads(Structure stair)
    {
        foreach (var (body,shape) in MeshMath.SolidPolygons(stair))
        {
            // Take the upward-facing edge of the physical tread, independent of the sprite.
            var polygon = MeshMath.Expand(MeshMath.WorldVertices(body,shape),Vector2.Zero,Vector2.Zero);
            Portal top = default;
            float longest = 0;
            for (int i = 0; i < polygon.Count; i++)
            {
                var a = MeshMath.Vec(polygon[i]); var b = MeshMath.Vec(polygon[(i+1)%polygon.Count]);
                float lengthSquared = Vector2.DistanceSquared(a,b);
                if (a.X <= b.X || lengthSquared <= longest) { continue; }
                top = new(b,a); longest = lengthSquared;
            }
            if (longest > 0) { yield return top; }
        }
    }

    private static bool Near(Rectangle a, Rectangle b, float margin)
        => a.Left <= b.Right + margin && a.Right >= b.Left - margin && a.Y >= b.Y - b.Height - margin && a.Y - a.Height <= b.Y + margin;

    private static bool WalkableEdge(Vector2[] vertices, int i, out Portal edge)
    {
        edge = default;
        // Test the physical slope before snapping the endpoints to the mesh grid.
        // The vertices include the pending item rotation even before its first update.
        var tangent = vertices[i] - vertices[(i+1)%vertices.Length];
        if (tangent.X < (MinWalkNormalY - 1e-6f) * tangent.Length()) { return false; }
        var a = MeshMath.Vec(MeshMath.Pt(vertices[i]));
        var b = MeshMath.Vec(MeshMath.Pt(vertices[(i + 1) % vertices.Length]));
        if (a.X <= b.X) { return false; }
        edge = new(b,a);
        return true;
    }

    private static Path64 WalkBand(Portal run, bool stairs)
    {
        var up = new Vector2(0,stairs ? StairHalfHeight : WalkBandHalfHeight);
        return [MeshMath.Pt(run.A-up),MeshMath.Pt(run.B-up),MeshMath.Pt(run.B+up),MeshMath.Pt(run.A+up)];
    }

    private static Paths64 ExposedEdges(Paths64 paths, (Path64 Path, Rect64 Bounds)[] obstacles)
    {
        var clip = new Clipper64();
        clip.AddOpenSubject(paths);
        var bounds = Clipper.GetBounds(paths);
        foreach (var (path,box) in obstacles)
        {
            if (box.left <= bounds.right && box.right >= bounds.left &&
                box.top <= bounds.bottom && box.bottom >= bounds.top) { clip.AddClip(path); }
        }
        var exposed = new Paths64();
        clip.Execute(ClipType.Difference,FillRule.NonZero,new Paths64(),exposed);
        return exposed;
    }

    private Dictionary<NavTag,Paths64> ExteriorLayers(Submarine sub, Paths64 solids, Paths64 free)
    {
        var layers = new Dictionary<NavTag,Paths64>();
        // Clip by owner before combining masks. A cut can split or reorder the treads.
        var lines = new Dictionary<(NavTag Tag, Structure Owner),Paths64>();
        foreach (var wall in Structure.WallList)
        {
            if (wall.Submarine != sub || wall.Removed || wall.IsDisabled || !wall.HasBody ||
                wall.StairDirection != Direction.None) { continue; }
            foreach (var (body,poly) in MeshMath.SolidPolygons(wall))
            {
                var vertices = MeshMath.WorldVertices(body,poly);
                for (int i = 0; i < vertices.Length; i++)
                {
                    if (WalkableEdge(vertices,i,out var edge))
                    { AddLine(edge,wall.IsPlatform ? NavTag.Platform : NavTag.Floor,wall); }
                }
            }
        }
        foreach (var stair in NavigationWorld.Instance.StairsFor(sub))
        {
            if (stair.Removed || stair.IsDisabled || stair.Submarine != sub) { continue; }
            foreach (var tread in StairTreads(stair)) { AddLine(tread,NavTag.Stairs,stair); }
        }

        // Clip the physical tread before raising it to the character's center.
        // Otherwise a floor inside a shallow room could project above its roof.
        // One grid unit above the edge avoids clipping against its own fixture.
        void AddLine(Portal edge, NavTag support, Structure owner)
        {
            if (!lines.TryGetValue((support,owner),out var paths)) { lines.Add((support,owner),paths = []); }
            paths.Add([MeshMath.Pt(edge.A + Vector2.UnitY),MeshMath.Pt(edge.B + Vector2.UnitY)]);
        }
        var rise = Vector2.UnitY * (WalkOffset - 1);
        var obstacles = solids.Select(path => (Path: path, Bounds: Clipper.GetBounds(path))).ToArray();
        foreach (var ((support,owner),paths) in lines)
        {
            var exposed = ExposedEdges(paths,obstacles);
            foreach (var line in exposed)
            {
                for (int i = 1; i < line.Count; i++)
                {
                    var a = MeshMath.Vec(line[i-1]) + rise;
                    var b = MeshMath.Vec(line[i]) + rise;
                    if (a.X == b.X) { continue; }
                    var run = a.X < b.X ? new Portal(a,b) : new Portal(b,a);
                    if (support == NavTag.Stairs) { StairRuns.Add((owner,run)); }
                    else if (support == NavTag.Platform) { (Platforms ??= []).Add((run,owner)); }
                    else { (ExteriorFloors ??= []).Add((run,owner)); }
                    var tag = NavTag.Walk | support;
                    if (!layers.TryGetValue(tag,out var bands)) { layers.Add(tag,bands = []); }
                    bands.Add(WalkBand(run,support == NavTag.Stairs));
                }
            }
        }
        var ladders = new Paths64();
        foreach (var ladder in Ladder.List)
        {
            var item = ladder.Item;
            if (item.Submarine != sub || item.Removed || item.IsHidden || item.NonInteractable) { continue; }
            // Only the actual ladder belongs outside. Indoor endpoint allowances
            // could otherwise cross a ceiling and mark empty water as climbable.
            var r = item.Rect;
            var band = MeshMath.Box(item.Position.X - LadderHalfWidth,r.Y - r.Height,item.Position.X + LadderHalfWidth,r.Y);
            if (band.Count == 0 || Clipper.Intersect(free,[band],FillRule.NonZero).Count == 0) { continue; }
            Ladders.Add(ladder);
            ladders.Add(band);
        }
        if (ladders.Count > 0) { layers.Add(NavTag.Climb,ladders); }
        return layers;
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
            var breakable = solid && item.Prefab.DamagedByRepairTools && WallApproach.ClearsOnBreak(item,body) ? item : null;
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

    private static Portal Slice(Portal line, float x1, float x2)
    {
        Vector2 At(float x) => Vector2.Lerp(line.A,line.B,(x-line.A.X)/(line.B.X-line.A.X));
        return new(At(x1),At(x2));
    }

    // Test the entire vertical segment from soles to center, not just its
    // endpoints. A thin deck may completely separate two otherwise free points.
    private void SupportedRuns(Portal line, List<Portal> result, List<(float Start,float End)> cuts, float height)
    {
        result.Clear();
        cuts.Clear();
        var a = line.A + bakeOffset;
        var b = line.B + bakeOffset;
        float low = Math.Min(a.Y,b.Y), high = Math.Max(a.Y,b.Y) + height;
        if (obstacles != null)
        foreach (var solid in obstacles)
        {
            if (solid.Selective != null || solid.Max.X <= a.X || solid.Min.X >= b.X ||
                solid.Max.Y <= low + 1 || solid.Min.Y >= high) { continue; }
            if (ExteriorObstacles.SweepBounds(solid.Points,a,b,new(0,1,0,height),out var span,0.01f))
            { cuts.Add(span); }
        }
        AddFreeSpans(line,cuts,result);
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

    private Paths64 Outdoors(RegionKey key, AgentShape agent)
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
                var contour = cell.Translation == Vector2.Zero
                    ? staticContours.GetOrCreateValue(cell).For(cell,agent)
                    : MeshMath.Expand(cell.BodyVertices.Select(v => v + cell.Translation), agent.Low, agent.High);
                blocked.Add(contour);
            }
        }
        ExteriorObstacles.AddTo(blocked, key, agent);
        if (agent.Character) { foreach (var contour in blocked) { AddObstacle(contour); } }
        return blocked.Count == 0 ? domain : Clipper.Difference(domain, blocked, FillRule.NonZero);
    }
}
