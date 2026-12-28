using System.Numerics;

namespace PathFindingOverhaul;

// Only values and privately owned geometry cross the simulation/worker boundary.
// Coordinates in a partition share one rigid transform.
internal readonly record struct QRamp(Vector2[] Extension);
internal readonly record struct QPose(Vector2 Origin, float Cos, float Sin)
{
    internal static QPose Identity => new(default, 1, 0);
    internal Vector2 World(Vector2 p) => Origin + new Vector2(Cos*p.X - Sin*p.Y, Sin*p.X + Cos*p.Y);
    internal Vector2 Local(Vector2 p)
    {
        p -= Origin;
        return new(Cos*p.X + Sin*p.Y, Cos*p.Y - Sin*p.X);
    }
}

internal readonly record struct QLink(int To, QPortal Span, Vector2 Landing, ushort? Gate = null,
    NavAction? Action = null, ushort? ArrivalGate = null, bool World = false, ushort? MiddleGate = null, ushort? PlatformId = null);

internal sealed class QFace(long id, int part, ushort? sub, ushort? hull, NavTag tags,
    Vector2 a, Vector2 b, Vector2 c, int layer = 0, float elevation = 0, ushort? ladder = null)
{
    internal readonly long Id = id;
    internal readonly int Part = part, Layer = layer;
    internal readonly ushort? Sub = sub, Hull = hull, Ladder = ladder;
    internal readonly NavTag Tags = tags;
    internal readonly Vector2 A = a, B = b, C = c;
    internal readonly float Elevation = elevation;
    internal QRamp[]? Ramps { get; init; }
    internal (int First,int Second)[]? Floor { get; init; }
    internal Vector2 Center => (A + B + C) / 3;
    internal QLink[] Links = [];
    internal bool Sea => Hull == null;
    internal Vector2 Closest(Vector2 p)
    {
        if (QueryGeometry.Cross(B-A,p-A) >= -0.01f && QueryGeometry.Cross(C-B,p-B) >= -0.01f &&
            QueryGeometry.Cross(A-C,p-C) >= -0.01f) { return p; }
        var x = QueryGeometry.Closest(A,B,p);
        var y = QueryGeometry.Closest(B,C,p);
        var z = QueryGeometry.Closest(C,A,p);
        if (Vector2.DistanceSquared(p,y) < Vector2.DistanceSquared(p,x)) { x = y; }
        return Vector2.DistanceSquared(p,z) < Vector2.DistanceSquared(p,x) ? z : x;
    }
}

internal sealed record QWall(ushort Id, Vector2 Origin, Vector2 Axis, float SectionSize, bool[] Intact)
{
    internal int Section(Vector2 hit) => (int)MathF.Floor(Vector2.Dot(Axis,hit-Origin)/SectionSize);
}

internal sealed class QSolid
{
    internal QWall? Wall { get; init; }
    internal ushort? Item { get; init; }
    internal readonly Vector2[] Points;
    internal readonly Vector2 Min, Max;
    internal readonly ushort? Selective;
    internal readonly bool Outside;
    internal QSolid(Vector2[] points, bool outside, ushort? selective = null)
    {
        Points = points;
        Outside = outside;
        Selective = selective;
        Min = Max = points[0];
        foreach (var v in points) { Min = Vector2.Min(Min,v); Max = Vector2.Max(Max,v); }
    }
}

internal sealed class QIndex
{
    private const int Cell = 2048;
    private readonly Dictionary<(int,int), List<int>> cells = [];
    // Freeze small partitions in traversal order to avoid empty bucket probes.
    private KeyValuePair<(int,int),List<int>>[]? ordered;
    internal void Freeze()
    {
        if (cells.Count is > 0 and <= 16)
        {
            ordered = cells.OrderBy(pair => pair.Key).ToArray();
            Bytes += 24 + ordered.Length*16;
        }
    }
    private Vector2 min = new(float.PositiveInfinity), max = new(float.NegativeInfinity);
    internal long Bytes { get; private set; }
    private static int Bucket(float x) => (int)MathF.Floor(x / Cell);
    internal void Add(int id, Vector2 lo, Vector2 hi)
    {
        ordered = null;
        if (!(lo.LengthSquared() < 1e16f && hi.LengthSquared() < 1e16f) ||
            (long)(Bucket(hi.X)-Bucket(lo.X)+1)*(Bucket(hi.Y)-Bucket(lo.Y)+1) > 1000000)
            throw new InvalidDataException("Spatial extent exceeds index limits");
        min = Vector2.Min(min,lo);
        max = Vector2.Max(max,hi);
        for (int x = Bucket(lo.X); x <= Bucket(hi.X); x++)
        for (int y = Bucket(lo.Y); y <= Bucket(hi.Y); y++)
        {
            if (!cells.TryGetValue((x,y), out var list)) { cells[(x,y)] = list = []; Bytes += 80; }
            list.Add(id);
            Bytes += 4;
        }
    }

    internal void Collect(Vector2 lo, Vector2 hi, HashSet<int> result)
    {
        lo = Vector2.Max(lo,min);
        hi = Vector2.Min(hi,max);
        if (lo.X > hi.X || lo.Y > hi.Y) { return; }
        int left = Bucket(lo.X), right = Bucket(hi.X), bottom = Bucket(lo.Y), top = Bucket(hi.Y);
        if ((long)(right-left+1)*(top-bottom+1) > cells.Count*3)
        {
            foreach (var ((x,y),list) in cells)
            {
                if (x >= left && x <= right && y >= bottom && y <= top)
                { foreach (int i in list) { result.Add(i); } }
            }
            return;
        }
        if (ordered != null && (right-left+1)*(top-bottom+1) >= ordered.Length)
        {
            foreach (var ((x,y),list) in ordered)
                if (x >= left && x <= right && y >= bottom && y <= top)
                    foreach (int i in list) result.Add(i);
            return;
        }
        for (int x = left; x <= right; x++)
        for (int y = bottom; y <= top; y++)
        {
            if (!cells.TryGetValue((x,y),out var list)) { continue; }
            foreach (int i in list) { result.Add(i); }
        }
    }
}

internal sealed class QPart(ushort? owner)
{
    internal readonly ushort? Owner = owner;
    internal readonly QIndex Faces = new(), Obstacles = new();
    internal readonly List<QSolid> Solids = [];
    internal long Bytes => Faces.Bytes + Obstacles.Bytes + solidBytes;
    private long solidBytes;
    internal void Add(QSolid solid)
    {
        Obstacles.Add(Solids.Count, solid.Min, solid.Max);
        Solids.Add(solid);
        solidBytes += 72 + solid.Points.Length*8;
    }
}

internal sealed class QMap(QPart[] parts, QFace[] faces)
{
    internal readonly QPart[] Parts = parts;
    internal readonly QFace[] Faces = faces;
    internal readonly Dictionary<long,int> ById = [];
    internal readonly Dictionary<NavBounds,int> Layers = [];
    internal readonly Dictionary<ushort,List<int>> Rooms = [];
    internal long Bytes { get; private set; }
    internal void Index()
    {
        for (int i = 0; i < Faces.Length; i++)
        {
            var f = Faces[i];
            ById[f.Id] = i;
            Parts[f.Part].Faces.Add(i,Vector2.Min(f.A,Vector2.Min(f.B,f.C)),Vector2.Max(f.A,Vector2.Max(f.B,f.C)));
            if (f.Hull is ushort room)
            {
                if (!Rooms.TryGetValue(room,out var list)) { Rooms.Add(room,list = []); }
                list.Add(i);
            }
            Bytes += 104 + f.Links.Length * 48;
        }
        foreach (var part in Parts) part.Faces.Freeze();
        Bytes += Parts.Sum(p => p.Bytes);
    }
}

internal readonly record struct QVessel(NavBounds Bounds, ushort[] Connected);
internal readonly record struct QTarget(ushort Id, NavOperation Method, Vector2 Position, float Range,
    bool Enabled, bool ThroughWalls = false, string[]? Species = null, Vector2? RequiredPosition = null,
    Vector2 HalfSize = default, NavBounds[]? Triggers = null, bool RequireTrigger = false)
{
    internal bool Allows(string? species) => Enabled && (Species == null || Matches(Species,species));

    internal static bool Matches(string[] names,string? species)
    {
        foreach (var name in names)
        { if (string.Equals(name,species,StringComparison.OrdinalIgnoreCase)) { return true; } }
        return false;
    }
}
// Clearance remaining if a particular door stays shut, relative to the original gap center.
internal readonly record struct QLeaf(ushort Gate, float Bottom, float Top);
internal readonly record struct QSection(ushort Gate,float Bottom,float Top);
internal sealed record QStack(int Below, int Above, QLeaf[] Leaves, QSection[]? Sections = null);
internal readonly record struct QGate(ushort Id, Vector2 Center, bool Horizontal, float Size,
    bool Enabled, bool Open, QTarget Door, QTarget[] Controls, bool Breach = false,
    int ExtraBelow = 0, int ExtraAbove = 0, QStack? Stack = null, bool Breakable = false)
{
    internal ushort PassageId => Door.Id != 0 ? Door.Id : Id;
}
internal readonly record struct QSwitch(bool Enabled, string[] Pass)
{
    internal bool Blocks(string? species) => Enabled && !QTarget.Matches(Pass,species);
}

public sealed partial class QuerySnapshot
{
    internal QuerySnapshot(QMap map, QPose[] poses)
    {
        Map = map;
        Poses = poses;
        Interior = map.Parts;
    }
    public long Version { get; internal init; }
    internal readonly Dictionary<ushort,RoomRisk> Risks = [];
    internal readonly QMap Map;
    internal readonly QPose[] Poses;
    internal QPart[] Interior;
    internal long InteriorBytes;
    internal readonly Dictionary<ushort,QGate> Gates = [];
    internal readonly HashSet<ushort> ProtectedVessels = [];
    internal readonly HashSet<ushort> BreakableItems = [], RemovedItems = [];
    internal readonly Dictionary<int,NavDestruction> BreakableTerrain = [];
    internal readonly Dictionary<ushort,QTarget> Ladders = [];
    internal readonly Dictionary<ushort,QSwitch> Switches = [];
    internal QSwitch[] Floors = [];
    internal readonly Dictionary<ushort,QVessel> Vessels = [];
    internal readonly Dictionary<ushort,float> Water = [];
    internal readonly HashSet<int> Inactive = [];
    internal readonly HashSet<ushort> RemovedRooms = [];
    internal readonly List<QFace> Wet = [];
    internal readonly QIndex WetIndex = new();
    internal readonly Dictionary<int,List<QLink>> Extra = [];
    internal float Bottom = float.NegativeInfinity, Top = float.PositiveInfinity;
    internal long StackBytes;
    internal long Bytes => Map.Bytes + InteriorBytes + Floors.Length*16 + Poses.Length*16 + Gates.Count*208 + StackBytes + Wet.Count*112 + WetIndex.Bytes +
        Extra.Count*128 + Water.Count*32 + Ladders.Count*96 + Vessels.Count*64;
    internal QFace Face(int i) => i < Map.Faces.Length ? Map.Faces[i] : Wet[i-Map.Faces.Length];
    internal ushort? Passage(ushort? id) => id is ushort key && Gates.TryGetValue(key,out var gate)
        ? gate.PassageId : id;
    internal void Link(int i, QLink edge)
    {
        if (!Extra.TryGetValue(i, out var edges)) { Extra.Add(i, edges = []); }
        edges.Add(edge);
    }

    internal void Nearby(Vector2 p, float radius, HashSet<int> results)
    {
        results.Clear();
        for (int i = 0; i < Map.Parts.Length; i++)
        {
            if (Map.Parts[i].Faces.Bytes == 0 || Inactive.Contains(i)) { continue; }
            var pose = Poses[i];
            var pad = new Vector2(radius * (Math.Abs(pose.Cos)+Math.Abs(pose.Sin)));
            var center = pose.Local(p);
            Map.Parts[i].Faces.Collect(center-pad, center+pad, results);
        }
        WetIndex.Collect(p-new Vector2(radius), p+new Vector2(radius), results);
    }
}
