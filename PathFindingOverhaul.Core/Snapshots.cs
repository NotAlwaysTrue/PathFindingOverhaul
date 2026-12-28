using System.Diagnostics;
using System.Numerics;
using System.Security.Cryptography;
using System.Text.Json;

namespace PathFindingOverhaul;

public readonly record struct RoomRisk(float Fire, float Pressure, float Flooding, float OxygenDeficit);
public readonly record struct Pose(Vector2 Origin, float Rotation = 0);
public sealed record SnapshotDelta
{
    public Dictionary<ushort,bool> Open { get; } = [];
    public Dictionary<ushort,float> Water { get; } = [];
    public Dictionary<ushort,RoomRisk> Risks { get; } = [];
    public Dictionary<int,Pose> Poses { get; } = [];
    public Dictionary<ushort,bool> RemovedItems { get; } = [];
}

public sealed partial class QuerySnapshot
{
    public long EstimatedBytes => Bytes;
    public NavQueryResult Query(NavQueryRequest request, NavQueryOptions? options = null, CancellationToken token = default)
        => new QueryKernel().Run(this,request,options ?? new(),Stopwatch.GetTimestamp(),token,default,0,Version);

    public QuerySnapshot Apply(SnapshotDelta changes)
    {
        var next = new QuerySnapshot(Map,changes.Poses.Count == 0 ? Poses : (QPose[])Poses.Clone())
        {
            Version = checked(Version+1), Interior = Interior, InteriorBytes = InteriorBytes, Floors = Floors,
            Top = Top, Bottom = Bottom, StackBytes = StackBytes
        };
        foreach (var (key,value) in Gates) next.Gates.Add(key,value);
        foreach (var (key,value) in Risks) next.Risks.Add(key,value);
        foreach (var (key,value) in Water) next.Water.Add(key,value);
        foreach (var (key,value) in Switches) next.Switches.Add(key,value);
        foreach (var (key,value) in Ladders) next.Ladders.Add(key,value);
        foreach (var (key,value) in Vessels) next.Vessels.Add(key,value);
        foreach (var (key,value) in BreakableTerrain) next.BreakableTerrain.Add(key,value);
        foreach (var (key,value) in Extra) next.Extra.Add(key,value);
        next.Inactive.UnionWith(Inactive);
        next.ProtectedVessels.UnionWith(ProtectedVessels);
        next.RemovedRooms.UnionWith(RemovedRooms);
        next.RemovedItems.UnionWith(RemovedItems);
        next.BreakableItems.UnionWith(BreakableItems);
        foreach (var f in Wet) next.AddWet(f);
        foreach (var (id,open) in changes.Open) next.Gates[id] = Gates[id] with { Open = open };
        foreach (var (id,risk) in changes.Risks) { SnapshotReader.CheckRisk(risk); next.Risks[id] = risk; }
        foreach (var (id,y) in changes.Water)
        {
            if (!float.IsFinite(y)) throw new ArgumentOutOfRangeException(nameof(changes));
            next.Water[id] = y;
        }
        foreach (var (id,removed) in changes.RemovedItems)
        {
            if (removed) next.RemovedItems.Add(id);
            else next.RemovedItems.Remove(id);
        }
        foreach (var (part,pose) in changes.Poses)
        {
            if (!float.IsFinite(pose.Rotation) || !(pose.Origin.LengthSquared() < 1e16f))
                throw new ArgumentOutOfRangeException(nameof(changes));
            if ((uint)part >= Poses.Length) throw new ArgumentOutOfRangeException(nameof(changes));
            var updated = new QPose(pose.Origin,MathF.Cos(pose.Rotation),MathF.Sin(pose.Rotation));
            if (updated != Poses[part]) next.MovePart(part, updated, changes);
        }
        return next;
    }

    // Face vertices and colliders are partition-local. Gates, controls, water and
    // dynamic links are captured in world space and must stay in the same frame.
    private void MovePart(int part, QPose updated, SnapshotDelta changes)
    {
        var previous = Poses[part];
        var delta = updated.Origin - previous.Origin;
        bool rotated = previous.Cos != updated.Cos || previous.Sin != updated.Sin;
        var gateIds = new HashSet<ushort>();
        var ladderIds = new HashSet<ushort>();
        var rooms = new HashSet<ushort>();
        static NotSupportedException Recapture() =>
            new("World-space links or rotated fixtures require a fresh snapshot.");
        if (Wet.Any(f => f.Part == part) || Extra.Any(pair => Face(pair.Key).Part == part ||
            pair.Value.Any(e => Face(e.To).Part == part))) throw Recapture();
        foreach (var f in Map.Faces)
        {
            if (f.Part != part) continue;
            if (f.Hull is ushort room) rooms.Add(room);
            if (f.Ladder is ushort ladder) ladderIds.Add(ladder);
            foreach (var edge in f.Links)
            {
                if (edge.World || Face(edge.To).Part != part) throw Recapture();
                if (edge.Gate is ushort gate) gateIds.Add(gate);
                if (edge.ArrivalGate is ushort peer) gateIds.Add(peer);
                if (edge.MiddleGate is ushort middle) gateIds.Add(middle);
            }
        }
        if (Poses.Length == 1) gateIds.UnionWith(Gates.Keys);
        foreach (ushort id in gateIds.ToArray())
        {
            if (Gates[id].Stack is not { } stack) continue;
            foreach (var leaf in stack.Leaves) gateIds.Add(leaf.Gate);
            if (stack.Sections != null) foreach (var section in stack.Sections) gateIds.Add(section.Gate);
        }
        if (rotated && (gateIds.Count > 0 || ladderIds.Count > 0 || rooms.Any(Water.ContainsKey))) throw Recapture();
        QTarget Move(QTarget target) => target with
        {
            Position = target.Position + delta, RequiredPosition = target.RequiredPosition + delta,
            Triggers = target.Triggers?.Select(b => new NavBounds(b.Left+delta.X,b.Bottom+delta.Y,
                b.Right+delta.X,b.Top+delta.Y)).ToArray()
        };
        foreach (var id in gateIds)
        {
            var gate = Gates[id];
            Gates[id] = gate with { Center = gate.Center + delta, Door = Move(gate.Door),
                Controls = Array.ConvertAll(gate.Controls,Move) };
        }
        foreach (var id in ladderIds) if (Ladders.TryGetValue(id,out var ladder)) Ladders[id] = Move(ladder);
        foreach (var id in rooms)
            if (Water.TryGetValue(id,out float y) && !changes.Water.ContainsKey(id)) Water[id] = y+delta.Y;
        Poses[part] = updated;
    }

    internal void AddWet(QFace f)
    {
        WetIndex.Add(Map.Faces.Length+Wet.Count,Vector2.Min(f.A,Vector2.Min(f.B,f.C)),Vector2.Max(f.A,Vector2.Max(f.B,f.C)));
        Wet.Add(f);
    }
}

public sealed class SnapshotBuilder
{
    private readonly List<StoredFace> faces = [];
    private readonly List<StoredSolid> solids = [];
    private readonly Dictionary<ushort,QGate> gates = [];
    public int Triangle(long id, ushort? room, NavTag tags, Vector2 a, Vector2 b, Vector2 c)
    {
        faces.Add(new(id,0,null,room,tags,a,b,c,0,0,null,null,null,[]));
        return faces.Count-1;
    }
    public void Link(int from,int to,Vector2 a,Vector2 b,ushort? gate = null,bool both = true)
    {
        faces[from].Links.Add(new(to,new(a,b),(a+b)/2,gate));
        if (both) Link(to,from,b,a,gate,false);
    }
    public void PlatformDrop(int from,int to,Vector2 departure,Vector2 landing,ushort platformId,ushort? gate = null)
    {
        if (platformId == 0 || !(departure.Y > landing.Y) || !float.IsFinite((departure-landing).LengthSquared()))
            throw new ArgumentException("A platform drop needs a surface and a lower landing");
        faces[from].Links.Add(new(to,new(departure,departure),landing,gate,NavAction.Drop,PlatformId:platformId));
    }
    public void Door(ushort id, Vector2 center, float size, bool open, bool manual = false, bool horizontal = true)
    {
        QTarget target = new(id,NavOperation.Manual,center,120,true);
        gates.Add(id,new(id,center,horizontal,size,true,open,target,manual ? [target] : [],Breakable:true));
    }
    public void Obstacle(IEnumerable<Vector2> polygon, bool outside, ushort? item = null) =>
        solids.Add(new(polygon.ToArray(),outside,null,item,null));
    public QuerySnapshot Build(long version = 1)
    {
        var part = new StoredPart(null,solids.ToArray());
        return new SnapshotData(version,[part],[part],faces.ToArray(),[],[],[QPose.Identity],new(gates),
            [],[],[],[],[],[],[],[],[],[],[],[],[],null,null).Restore();
    }
}

internal sealed record StoredFace(long Id,int Part,ushort? Sub,ushort? Hull,NavTag Tags,Vector2 A,Vector2 B,Vector2 C,
    int Layer,float Elevation,ushort? Ladder,QRamp[]? Ramps,(int First,int Second)[]? Floor,List<QLink> Links)
{
    internal static StoredFace From(QFace f) => new(f.Id,f.Part,f.Sub,f.Hull,f.Tags,f.A,f.B,f.C,f.Layer,
        f.Elevation,f.Ladder,f.Ramps,f.Floor,[.. f.Links]);
    internal QFace Restore() => new(Id,Part,Sub,Hull,Tags,A,B,C,Layer,Elevation,Ladder)
        { Ramps = Ramps, Floor = Floor, Links = Links.ToArray() };
}

internal sealed record StoredSolid(Vector2[] Points,bool Outside,ushort? Selective,ushort? Item,QWall? Wall);
internal sealed record StoredPart(ushort? Owner,StoredSolid[] Solids)
{
    internal static StoredPart From(QPart p) => new(p.Owner,p.Solids.Select(s =>
        new StoredSolid(s.Points,s.Outside,s.Selective,s.Item,s.Wall)).ToArray());
    internal QPart Restore()
    {
        QPart part = new(Owner);
        foreach (var s in Solids)
        {
            if (s.Points.Length < 3 || s.Wall is { SectionSize: <= 0 } || s.Wall is { Intact:null })
                throw new InvalidDataException("Invalid collider");
            part.Add(new(s.Points,s.Outside,s.Selective) { Item = s.Item, Wall = s.Wall });
        }
        return part;
    }
}

internal sealed record SnapshotData(long Version,StoredPart[] Parts,StoredPart[] Interior,StoredFace[] Faces,
    StoredFace[] Wet,(NavBounds Box,int Layer)[] Layers,QPose[] Poses,Dictionary<ushort,QGate> Gates,
    Dictionary<ushort,QTarget> Ladders,Dictionary<ushort,QSwitch> Switches,QSwitch[] Floors,
    Dictionary<ushort,QVessel> Vessels,Dictionary<ushort,float> Water,Dictionary<ushort,RoomRisk> Risks,
    Dictionary<int,List<QLink>> Extra,Dictionary<int,NavDestruction> Terrain,HashSet<int> Inactive,
    HashSet<ushort> ProtectedVessels,HashSet<ushort> BreakableItems,HashSet<ushort> RemovedItems,
    HashSet<ushort> RemovedRooms,float? Bottom,float? Top)
{
    internal static SnapshotData From(QuerySnapshot s) => new(s.Version,s.Map.Parts.Select(StoredPart.From).ToArray(),
        s.Interior.Select(StoredPart.From).ToArray(),s.Map.Faces.Select(StoredFace.From).ToArray(),
        s.Wet.Select(StoredFace.From).ToArray(),s.Map.Layers.Select(x => (x.Key,x.Value)).ToArray(),s.Poses,
        s.Gates,s.Ladders,s.Switches,s.Floors,s.Vessels,s.Water,s.Risks,s.Extra,s.BreakableTerrain,s.Inactive,
        s.ProtectedVessels,s.BreakableItems,s.RemovedItems,s.RemovedRooms,
        float.IsFinite(s.Bottom) ? s.Bottom : null,float.IsFinite(s.Top) ? s.Top : null);

    internal QuerySnapshot Restore()
    {
        int count = checked(Faces.Length+Wet.Length);
        bool Part(int index) => (uint)index < Parts.Length;
        bool Missing(ushort? gate) => gate is ushort id && !Gates.ContainsKey(id);
        void CheckLinks(List<QLink> edges)
        {
            foreach (var e in edges)
                if ((uint)e.To >= count || Missing(e.Gate) || Missing(e.ArrivalGate) || Missing(e.MiddleGate) ||
                    e.PlatformId is ushort platform && (platform == 0 || e.Action != NavAction.Drop) ||
                    e.Action is { } a && !Enum.IsDefined(a)) throw new InvalidDataException("Invalid edge");
        }
        if (Version < 0 || Parts.Length == 0 || Poses.Length != Parts.Length || Interior.Length != Parts.Length ||
            Poses.Any(p => !(Math.Abs(p.Cos*p.Cos+p.Sin*p.Sin-1) < .0001f && p.Origin.LengthSquared() < 1e16f)) ||
            Inactive.Any(i => !Part(i)) || Terrain.Keys.Any(i => !Part(i)) || Top <= Bottom)
            throw new InvalidDataException("Invalid partition");
        HashSet<long> ids = [];
        foreach (var f in Faces.Concat(Wet))
        {
            if (!Part(f.Part) || !ids.Add(f.Id) || f.Floor?.Any(x => (uint)x.First >= Floors.Length ||
                x.Second < -1 || x.Second >= Floors.Length) == true || f.Ramps?.Any(r => r.Extension == null) == true)
                throw new InvalidDataException("Invalid face");
            CheckLinks(f.Links);
        }
        foreach (var (index,edges) in Extra)
        {
            if ((uint)index >= count) throw new InvalidDataException("Invalid source");
            CheckLinks(edges);
        }
        foreach (var (id,g) in Gates)
            if (id != g.Id || !(g.Size > 0) || g.Controls == null || g.Stack?.Leaves.Any(l => Missing(l.Gate)) == true ||
                g.Stack?.Sections?.Any(l => Missing(l.Gate) || l.Bottom >= l.Top) == true)
                throw new InvalidDataException("Invalid gate");
        foreach (var risk in Risks.Values) SnapshotReader.CheckRisk(risk);
        if (Floors.Concat(Switches.Values).Any(s => s.Pass == null) ||
            Vessels.Values.Any(v => !v.Bounds.Valid || v.Connected == null)) throw new InvalidDataException("Invalid state");
        var map = new QMap(Parts.Select(p => p.Restore()).ToArray(),Faces.Select(f => f.Restore()).ToArray());
        foreach (var (box,layer) in Layers) map.Layers.Add(box,layer);
        map.Index();
        var s = new QuerySnapshot(map,Poses) { Version = Version, Floors = Floors,
            Interior = Interior.Select(p => p.Restore()).ToArray(),
            Bottom = Bottom ?? float.NegativeInfinity, Top = Top ?? float.PositiveInfinity };
        s.InteriorBytes = s.Interior.Sum(p => p.Bytes);
        foreach (var f in Wet) s.AddWet(f.Restore());
        foreach (var (k,v) in Gates) s.Gates.Add(k,v);
        foreach (var (k,v) in Extra) s.Extra.Add(k,v);
        foreach (var (k,v) in Water) s.Water.Add(k,v);
        foreach (var (k,v) in Risks) s.Risks.Add(k,v);
        foreach (var (k,v) in Terrain) s.BreakableTerrain.Add(k,v);
        foreach (var (k,v) in Switches) s.Switches.Add(k,v);
        foreach (var (k,v) in Ladders) s.Ladders.Add(k,v);
        foreach (var (k,v) in Vessels) s.Vessels.Add(k,v);
        s.ProtectedVessels.UnionWith(ProtectedVessels);
        s.Inactive.UnionWith(Inactive);
        s.RemovedRooms.UnionWith(RemovedRooms);
        s.RemovedItems.UnionWith(RemovedItems);
        s.BreakableItems.UnionWith(BreakableItems);
        return s;
    }
}

public static class SnapshotWriter
{
    public const int FormatVersion = 1;
    internal static readonly JsonSerializerOptions Options = new() { IncludeFields = true };
    public static string Json(QuerySnapshot snapshot) => JsonSerializer.Serialize(SnapshotData.From(snapshot),
        new JsonSerializerOptions(Options) { WriteIndented = true });
    public static void Write(Stream stream,QuerySnapshot snapshot)
    {
        var bytes = JsonSerializer.SerializeToUtf8Bytes(SnapshotData.From(snapshot),Options);
        if (bytes.Length > SnapshotReader.MaxSize) throw new InvalidDataException("Snapshot too large");
        using var writer = new BinaryWriter(stream,System.Text.Encoding.UTF8,true);
        writer.Write("PFOS"u8);
        writer.Write(FormatVersion);
        writer.Write(bytes.Length);
        writer.Write(SHA256.HashData(bytes));
        writer.Write(bytes);
    }
}

public static class SnapshotReader
{
    internal const int MaxSize = 128*1024*1024;
    internal static void CheckRisk(RoomRisk r)
    {
        if (!float.IsFinite(r.Fire+r.Pressure+r.Flooding+r.OxygenDeficit) ||
            r.Fire < 0 || r.Pressure < 0 || r.Flooding < 0 || r.OxygenDeficit < 0)
            throw new InvalidDataException("Invalid risk");
    }
    public static QuerySnapshot Read(Stream stream)
    {
        try
        {
            using var reader = new BinaryReader(stream,System.Text.Encoding.UTF8,true);
            if (!reader.ReadBytes(4).AsSpan().SequenceEqual("PFOS"u8) || reader.ReadInt32() != SnapshotWriter.FormatVersion)
                throw new InvalidDataException("Unsupported snapshot format");
            int length = reader.ReadInt32();
            if (length is <= 0 or > MaxSize) throw new InvalidDataException("Invalid length");
            var hash = reader.ReadBytes(32);
            var data = reader.ReadBytes(length);
            if (length != data.Length || stream.ReadByte() != -1 || !SHA256.HashData(data).AsSpan().SequenceEqual(hash))
                throw new InvalidDataException("Snapshot integrity check failed");
            var input = new Utf8JsonReader(data);
            while (input.Read())
                if (input.TokenType == JsonTokenType.Number && !float.IsFinite(input.GetSingle()))
                    throw new InvalidDataException("Non-finite number");
            return JsonSerializer.Deserialize<SnapshotData>(data,SnapshotWriter.Options)!.Restore();
        }
        catch (Exception e) when (e is JsonException or EndOfStreamException or ArgumentException or
            NullReferenceException or OverflowException or FormatException)
        { throw new InvalidDataException("Malformed snapshot",e); }
    }
}
