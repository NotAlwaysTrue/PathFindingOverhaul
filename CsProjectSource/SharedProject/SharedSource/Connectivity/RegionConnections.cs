using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class NavigationWorld
{
    // Search room/tile connectivity first. An optimistic connection here only admits a
    // region to the detailed search; the triangle and action checks still decide passage.
    internal HashSet<RegionKey>? Corridor(RegionKey first, RegionKey last, AgentShape shape, float width, Vector2 a, Vector2 b,
        bool ignoreDoorAccess = false)
    {
        if (first == last) { return [first]; }
        var open = new PriorityQueue<RegionKey, float>();
        var distance = new Dictionary<RegionKey, float> { [first] = 0 };
        var parent = new Dictionary<RegionKey, RegionKey>();
        var closed = new HashSet<RegionKey>();
        open.Enqueue(first, 0);
        while (open.TryDequeue(out var k, out _))
        {
            if (!closed.Add(k)) { continue; }
            if (k == last)
            {
                var result = new HashSet<RegionKey> { k };
                while (parent.TryGetValue(k, out var prev)) { result.Add(prev); k = prev; }
                return result;
            }
            foreach (var next in CoarseEdges(k))
            {
                if (closed.Contains(next)) { continue; }
                float d = distance[k] + Vector2.Distance(k.WorldCenter, next.WorldCenter);
                if (distance.TryGetValue(next, out var old) && d >= old) { continue; }
                distance[next] = d; parent[next] = k;
                open.Enqueue(next, d + Vector2.Distance(next.WorldCenter, last.WorldCenter));
            }
        }
        return null;

        IEnumerable<RegionKey> CoarseEdges(RegionKey k)
        {
            if (frozen && breachedWalls.Count != 0)
            {
                foreach (var neighbor in BreachNeighbors(k,shape,width)) { yield return neighbor; }
            }
            if (k.Hull is Hull h)
            {
                foreach (var g in h.ConnectedGaps)
                {
                    if (!Usable(g, width, shape, ignoreDoorAccess)) { continue; }
                    if (g.linkedTo.OfType<Hull>().FirstOrDefault(o => o != h) is Hull other) { yield return RegionKey.Room(other); }
                    else if (!g.IsRoomToRoom) { yield return OpenWaterKey(OutsidePoint(g,h,shape),shape,h.Submarine); }
                }
                foreach (var other in AdjacentRooms(h)) { yield return RegionKey.Room(other); }
                if (frozen && dockingRooms.TryGetValue(h,out var ports))
                {
                    foreach (var port in ports)
                    { if (DockPeer(port,shape,width) is { } peer) { yield return RegionKey.Room(peer.Hull); } }
                }
                yield break;
            }
            var mesh = Geometry(k, shape);
            var index = GetShellIndex(shape);
            if (k.IsShell && index.Shells.TryGetValue(mesh,out var contacts))
            { foreach (var c in contacts) { if (c.SeaFace!=null) { yield return c.Tile; } } }
            else if (index.Tiles.TryGetValue(k,out var incoming))
            { foreach (var c in incoming) { yield return c.ShellFace.Region.Key; } }
            if (k.IsOcean) foreach (var (dx, dy) in Directions)
            {
                var next = new RegionKey(null, k.X + dx, k.Y + dy);
                if (InBounds(next, a, b) && mesh.Boundary.Any(e => TileSide(e.Edge, k, dx, dy))) { yield return next; }
            }
            if (!shape.Character) { yield break; }
            if (OutsideGaps(k, shape) is not { } gaps) { yield break; }
            foreach (var (g, inside) in gaps)
            {
                if (Usable(g, width, shape, ignoreDoorAccess)) { yield return RegionKey.Room(inside); }
            }
        }
    }

    private static readonly (int, int)[] Directions = [(1, 0), (-1, 0), (0, 1), (0, -1)];
    [ThreadStatic] private static List<float>? segmentCuts;
    [ThreadStatic] private static List<(float Start,float End)>? faceIntervals;
    // A helm may skip a nearby corner only when the whole vessel fits along the
    // shortcut. Each triangle clips a line interval in configuration space.
    internal bool SegmentFits(Vector2 a, Vector2 b, AgentShape shape, List<Region>? traversed = null)
    {
        using var timing = new SimulationTime.Section();
        if (ExteriorObstacles.Blocked(a,b,shape)) { return false; }
        if (a == b)
        { return !OceanClearanceBlocked(a,b,shape,null) && Geometry(RegionKey.Ocean(a),shape).Project(a,0.1f).Face != null; }
        var cuts = segmentCuts ??= new();
        cuts.Clear(); cuts.Add(0); cuts.Add(1);
        void GridCuts(float u, float v)
        {
            if (u == v) { return; }
            int size = RegionKey.TileSize;
            for (int i = (int)Math.Floor(Math.Min(u, v) / size) + 1; i * size < Math.Max(u, v); i++)
            { cuts.Add((i * size - u) / (v - u)); }
        }
        GridCuts(a.X, b.X); GridCuts(a.Y, b.Y); cuts.Sort();
        for (int i = 1; i < cuts.Count; i++)
        {
            if (cuts[i] - cuts[i - 1] < 0.000001f) { continue; }
            Vector2 p = Vector2.Lerp(a, b, cuts[i - 1]), q = Vector2.Lerp(a, b, cuts[i]);
            if (OceanClearanceBlocked(p,q,shape,null)) { return false; }
            var region = Geometry(RegionKey.Ocean((p + q) / 2), shape);
            if (traversed != null && (traversed.Count == 0 || traversed[^1] != region)) { traversed.Add(region); }
            var intervals = faceIntervals ??= new();
            intervals.Clear();
            foreach (var face in region.RawFaces)
            {
                if (face.Clip(p,q,out float lo,out float hi)) { intervals.Add((lo,hi)); }
            }
            if (!MeshMath.CoversSegment(intervals)) { return false; }
        }
        return true;
    }
    private bool InBounds(RegionKey k, Vector2 start, Vector2 end)
    {
        if (SeaBounds is { } bounds) { return bounds.Contains(k.X, k.Y); }
        int size = RegionKey.TileSize;
        if (Level.Loaded is Level l) { return InLevelSeaBounds(k, l); }
        return k.X >= Math.Floor(Math.Min(start.X, end.X) / size) - 2 && k.X <= Math.Floor(Math.Max(start.X, end.X) / size) + 2 &&
               k.Y >= Math.Floor(Math.Min(start.Y, end.Y) / size) - 2 && k.Y <= Math.Floor(Math.Max(start.Y, end.Y) / size) + 2;
    }

    internal static bool Adjacent(Rectangle a, Rectangle b)
    {
        int width = Math.Min(a.Right,b.Right) - Math.Max(a.Left,b.Left);
        int height = Math.Min(a.Y,b.Y) - Math.Max(a.Y-a.Height,b.Y-b.Height);
        return width >= 0 && height >= 0 && (width > 0 || height > 0);
    }

    internal static bool FillsHatch(Gap gap, Hull room)
    {
        if (!gap.IsRoomToRoom || gap.IsHorizontal || gap.ConnectedDoor == null ||
            gap.Submarine != room.Submarine) { return false; }
        var opening = gap.Rect;
        var bounds = room.Rect;
        return bounds.Y > gap.ConnectedDoor.Item.Position.Y && bounds.Y - bounds.Height < gap.ConnectedDoor.Item.Position.Y &&
            bounds.Left >= opening.Left && bounds.Right <= opening.Right &&
            bounds.Y <= opening.Y && bounds.Y - bounds.Height >= opening.Y - opening.Height;
    }

    private static bool CoversSeam(Gap gap, Portal edge, AgentShape shape)
    {
        var r = gap.WorldRect;
        return Math.Max(edge.A.X, edge.B.X) >= r.Left - shape.Right - 2 && Math.Min(edge.A.X, edge.B.X) <= r.Right - shape.Left + 2 &&
               Math.Max(edge.A.Y, edge.B.Y) >= r.Y - r.Height - shape.Top - 2 && Math.Min(edge.A.Y, edge.B.Y) <= r.Y - shape.Bottom + 2;
    }

    internal static bool ClipOpening(Portal edge, Gap gap, AgentShape shape, out Portal opening)
    {
        opening = default;
        var (lo,hi) = OpeningLimits(gap,shape);
        float a = gap.IsHorizontal ? edge.A.Y : edge.A.X;
        float b = gap.IsHorizontal ? edge.B.Y : edge.B.X;
        if (hi <= lo || Math.Abs(b-a) < 0.01f) { return false; }
        float t1 = (lo-a)/(b-a), t2 = (hi-a)/(b-a);
        float start = Math.Max(0,Math.Min(t1,t2)), end = Math.Min(1,Math.Max(t1,t2));
        if ((end-start)*Math.Abs(b-a) < 1) { return false; }
        opening = new(Vector2.Lerp(edge.A,edge.B,start),Vector2.Lerp(edge.A,edge.B,end));
        return true;
    }

    private static bool TileSide(Portal p, RegionKey k, int dx, int dy)
    {
        int line = (dx != 0 ? k.X + (dx > 0 ? 1 : 0) : k.Y + (dy > 0 ? 1 : 0)) * RegionKey.TileSize;
        return dx != 0 ? p.A.X == line && p.B.X == line : p.A.Y == line && p.B.Y == line;
    }

    private static IEnumerable<Crossing> Seams(Face face, Region other)
    {
        foreach (var a in face.Region.Boundary)
        {
            if (a.Face != face) { continue; }
            foreach (var b in other.Boundary)
            {
                if (MeshMath.Overlap(a.Edge.Offset(face.Region.Offset), b.Edge.Offset(other.Offset), out var shared))
                { yield return new(b.Face, shared, shared.Middle); }
            }
        }
    }
}
