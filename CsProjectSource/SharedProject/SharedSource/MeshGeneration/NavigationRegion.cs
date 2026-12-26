using Barotrauma;
using Barotrauma.Items.Components;
using Clipper2Lib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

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
    internal readonly int WalkOffset;
    internal readonly bool HeightVariant;
    private readonly RoomGeometry? roomGeometry;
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

#if !DEBUG
    internal (Face? Face, Vector2 Point) Project(Vector2 world, float maxDistance, Func<Face, Vector2, bool>? allowed = null)
        => ProjectCore(ToLocal(world), maxDistance, allowed, RawFaces);
#endif

    private (Face? Face, Vector2 Point) ProjectCore(Vector2 p, float maxDistance,
#if DEBUG
        Func<Vector2, float>? preference,
#endif
        Func<Face, Vector2, bool>? allowed, List<Face> faces)
    {
        Vector2 result = default;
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
}
