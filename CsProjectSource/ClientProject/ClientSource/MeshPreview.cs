using System.Diagnostics;
using Barotrauma;
using Clipper2Lib;
using Microsoft.Xna.Framework;
using Microsoft.Xna.Framework.Graphics;

namespace PathFindingRework;

internal sealed class MeshPreview(bool ocean)
{
    private enum MeshTag { Sea, Exterior, Terrain, Walk, Swim, Crouch, Ladder, Stairs, Link }
    private static readonly (string Label, Color Color)[] legend =
    [
        ("Sea", new(49, 111, 203, 55)),
        ("Exterior", new(58, 201, 159, 85)),
        ("Terrain", new(172, 117, 221, 100)),
        ("Walk", new(56, 215, 221, 106)),
        ("Swim", new(69, 166, 249, 118)),
        ("Crouch", new(231, 110, 181, 140)),
        ("Ladder", new(244, 198, 77, 121)),
        ("Stairs", new(246, 133, 65, 120)),
        ("Link", Color.LimeGreen)
    ];
    private static readonly MeshPreview primary = new(ocean: false), sea = new(ocean: true);
    private const int SwimBlockSize = 16;
    private readonly record struct SwimBlock(int Left, int Top, int Right, int Bottom);
    private readonly record struct Connection(Region From, Region To, Vector2 Start, Vector2 End, Vector2? Joint,
        Gap Gap, Gap? ArrivalGap, AgentShape Shape);
    private readonly record struct Binding(Submarine? Frame, MovingSurface? Surface)
    {
        internal static Binding From(Region region) => new(region.Key.Frame, region.Key.Surface);
    }
    private sealed record Snapshot(Region Region, FaceIsland[] Islands, VertexPositionColor[] Vertices,
        Connection[] Connections, long Revision, long BreachRevision)
    {
        internal VertexPositionColor[]? DryVertices { get; init; }
        internal VertexPositionColor[]? StaticSwimFill { get; init; }
        internal List<VertexPositionColor>? WaterVertices { get; private set; }
        private float waterline = float.NaN;
        internal VertexPositionColor[] FillVertices => DryVertices ?? StaticSwimFill ?? Vertices;

        internal bool UpdateWaterFill()
        {
            if (Region.Key.Hull is not Hull hull) { return false; }
            // Cached vertices are already in render coordinates (Y increases downwards).
            var rect = hull.WorldRect;
            bool hasWater = hull.WaterVolume > 0 && rect.Width > 0 && rect.Height > 0;
            float bottom = rect.Y - rect.Height;
            // The editor changes volume without advancing the hull water simulation.
            float surface = Screen.Selected is SubEditorScreen ? bottom + hull.WaterVolume / Math.Max(1, rect.Width) : hull.WorldSurface;
            float line = hasWater ? -Region.ToLocal(new(0, Math.Clamp(surface, bottom, rect.Y))).Y : float.PositiveInfinity;
            if (line == waterline) { return false; }
            waterline = line;
            bool changed = WaterVertices is { Count: > 0 };
            WaterVertices?.Clear();
            if (!hasWater) { return changed; }
            var min = Region.ToLocal(new(rect.Left, rect.Y));
            var max = Region.ToLocal(new(rect.Right, bottom));
            if (line >= -max.Y) { return changed; }
            WaterVertices ??= new(6);
            AppendRectangle(min.X, line, max.X, -max.Y, legend[(int)MeshTag.Swim].Color, WaterVertices);
            return true;
        }
    }

    private sealed class BoundMesh(Region frame, Snapshot[] parts)
    {
        internal readonly Region Frame = frame;
        private VertexPositionColor[]? vertices;
        private int firstVertex;
        private int dryStart;

        internal ArraySegment<VertexPositionColor> PrepareFill()
        {
            bool changed = vertices == null;
            if (vertices == null)
            {
                // Reserve one quad per hull before the static geometry so water updates
                // can keep a single draw call without copying any dry vertices.
                dryStart = parts.Count(p => p.Region.Key.Hull != null) * 6;
                firstVertex = dryStart;
                vertices = new VertexPositionColor[dryStart + parts.Sum(p => p.FillVertices.Length)];
                int at = dryStart;
                foreach (var part in parts)
                {
                    var fill = part.FillVertices;
                    fill.CopyTo(vertices, at);
                    at += fill.Length;
                }
            }
            foreach (var part in parts) { changed |= part.UpdateWaterFill(); }
            if (changed)
            {
                firstVertex = dryStart - parts.Sum(p => p.WaterVertices?.Count ?? 0);
                int at = firstVertex;
                foreach (var part in parts)
                {
                    if (part.WaterVertices is not { Count: > 0 } water) { continue; }
                    water.CopyTo(vertices, at);
                    at += water.Count;
                }
            }
            return new(vertices, firstVertex, vertices.Length - firstVertex);
        }
    }

    private static SwimBlock[] BuildSwimBlocks(VertexPositionColor[] vertices)
    {
        var rows = new List<SwimBlock>();
        for (int i = 0; i < vertices.Length; i += 3)
        {
            var triangle = vertices.AsSpan(i, 3);
            float a = triangle[0].Position.Y, b = triangle[1].Position.Y, c = triangle[2].Position.Y;
            int first = (int)Math.Ceiling(Math.Min(a, Math.Min(b, c)) / SwimBlockSize - 0.5f);
            int last = (int)Math.Floor(Math.Max(a, Math.Max(b, c)) / SwimBlockSize - 0.5f);
            for (int row = first; row <= last; row++)
            {
                float y = (row + 0.5f) * SwimBlockSize;
                float left = float.PositiveInfinity, right = float.NegativeInfinity;
                for (int edge = 0; edge < 3; edge++)
                {
                    var start = triangle[edge].Position;
                    var end = triangle[(edge + 1) % 3].Position;
                    if (y < Math.Min(start.Y, end.Y) || y > Math.Max(start.Y, end.Y)) { continue; }
                    float x = start.Y == end.Y ? end.X : MathHelper.Lerp(start.X, end.X, (y - start.Y) / (end.Y - start.Y));
                    left = Math.Min(left, start.Y == end.Y ? Math.Min(start.X, end.X) : x);
                    right = Math.Max(right, start.Y == end.Y ? Math.Max(start.X, end.X) : x);
                }
                if (left > right) { continue; }
                int from = (int)Math.Ceiling(left / SwimBlockSize - 0.5f);
                int to = (int)Math.Floor(right / SwimBlockSize - 0.5f) + 1;
                if (from < to) { rows.Add(new(from, row, to, row + 1)); }
            }
        }
        rows.Sort(static (a, b) => a.Top != b.Top ? a.Top.CompareTo(b.Top) : a.Left.CompareTo(b.Left));
        // Batch adjoining cells into rectangles. Every edge remains on the square grid.
        var blocks = new List<SwimBlock>();
        var lastBlock = new Dictionary<(int Left, int Right), int>();
        for (int i = 0; i < rows.Count;)
        {
            var row = rows[i++];
            while (i < rows.Count && rows[i].Top == row.Top && rows[i].Left <= row.Right)
            { row = row with { Right = Math.Max(row.Right, rows[i++].Right) }; }
            var span = (row.Left, row.Right);
            if (lastBlock.TryGetValue(span, out int index) && blocks[index].Bottom == row.Top)
            { blocks[index] = blocks[index] with { Bottom = row.Bottom }; }
            else
            {
                lastBlock[span] = blocks.Count;
                blocks.Add(row);
            }
        }
        return blocks.ToArray();
    }

    private static VertexPositionColor[] BuildExteriorFill(VertexPositionColor[] vertices)
    {
        if (vertices.Length == 0) { return []; }
        const int scale = PreviewConnectivity.ClipScale;
        var paths = new Paths64(vertices.Length / 3);
        for (int i = 0; i < vertices.Length; i += 3)
        {
            var triangle = new Path64(3);
            for (int j = i; j < i + 3; j++)
            {
                var p = vertices[j].Position;
                triangle.Add(MeshMath.Pt(new Vector2(p.X, p.Y) * scale));
            }
            if (Clipper.Area(triangle) < 0) { triangle.Reverse(); }
            paths.Add(triangle);
        }

        var outline = Clipper.Union(paths, FillRule.NonZero);
        var bounds = Clipper.GetBounds(outline);
        bool rectangular = !bounds.IsEmpty() && Clipper.Area(outline) == (double)bounds.Width * bounds.Height;
        var core = rectangular ? bounds : FindExteriorRectangle(vertices, outline);
        var fill = new List<VertexPositionColor>();
        var color = vertices[0].Color;
        var edges = outline;
        if (!core.IsEmpty())
        {
            AppendRectangle((float)core.left / scale, (float)core.top / scale,
                (float)core.right / scale, (float)core.bottom / scale, color, fill);
            if (rectangular) { return fill.ToArray(); }
            edges = Clipper.Difference(outline, new() { core.AsPath() }, FillRule.NonZero);
        }
        if (edges.Count > 0)
        {
            if (Clipper.Triangulate(edges, out var triangles) != TriangulateResult.success) { return vertices; }
            foreach (var triangle in triangles)
            {
                foreach (var p in triangle)
                {
                    var point = MeshMath.Vec(p) / scale;
                    fill.Add(new(new(point.X, point.Y, 0), color));
                }
            }
        }
        return fill.Count > 0 ? fill.ToArray() : vertices;
    }

    private static Rect64 FindExteriorRectangle(VertexPositionColor[] vertices, Paths64 outline)
    {
        const int step = SwimBlockSize * PreviewConnectivity.ClipScale;
        foreach (var block in BuildSwimBlocks(vertices)
            .OrderByDescending(b => (long)(b.Right - b.Left) * (b.Bottom - b.Top)).Take(8))
        {
            var candidate = new Rect64((long)block.Left * step, (long)block.Top * step,
                (long)block.Right * step, (long)block.Bottom * step);
            if (Covered(candidate)) { return candidate; }
            // Cell centres can be inside even when an edge crosses their corners.
            candidate = new(candidate.left + step / 2, candidate.top + step / 2,
                candidate.right - step / 2, candidate.bottom - step / 2);
            if (Covered(candidate)) { return candidate; }
        }
        // Narrow or sloped regions may have no complete sampling cell. Use a
        // rectangle inside an actual face so only the surrounding outline needs triangles.
        Rect64 best = default;
        double bestArea = 0;
        const int scale = PreviewConnectivity.ClipScale;
        for (int i = 0; i < vertices.Length; i += 3)
        {
            var a = vertices[i].Position;
            var b = vertices[i + 1].Position;
            var c = vertices[i + 2].Position;
            var size = Vector3.Max(a, Vector3.Max(b, c)) - Vector3.Min(a, Vector3.Min(b, c));
            if (size.X <= 0 || size.Y <= 0) { continue; }
            var center = (a + b + c) / 3;
            float factor = Math.Min(Fit(a,b), Math.Min(Fit(b,c), Fit(c,a))) * 0.98f;
            if (!(factor > 0)) { continue; }
            var candidate = new Rect64((long)Math.Ceiling((center.X - size.X * factor) * scale),
                (long)Math.Ceiling((center.Y - size.Y * factor) * scale),
                (long)Math.Floor((center.X + size.X * factor) * scale),
                (long)Math.Floor((center.Y + size.Y * factor) * scale));
            if (candidate.IsEmpty()) { continue; }
            double area = (double)candidate.Width * candidate.Height;
            if (area <= bestArea) { continue; }
            best = candidate;
            bestArea = area;

            float Fit(Vector3 start, Vector3 end)
            {
                var edge = end - start;
                var delta = center - start;
                return Math.Abs(edge.X * delta.Y - edge.Y * delta.X) /
                    (Math.Abs(edge.Y) * size.X + Math.Abs(edge.X) * size.Y);
            }
        }
        return Covered(best) ? best : default;

        bool Covered(Rect64 candidate) => !candidate.IsEmpty() &&
            Clipper.Difference(new() { candidate.AsPath() }, outline, FillRule.NonZero).Count == 0;
    }

    private static void AppendRectangle(float left, float top, float right, float bottom,
        Color color, List<VertexPositionColor> vertices)
    {
        var a = new Vector3(left, top, 0);
        var b = new Vector3(right, top, 0);
        var c = new Vector3(right, bottom, 0);
        var d = new Vector3(left, bottom, 0);
        vertices.Add(new(a,color));
        vertices.Add(new(b,color));
        vertices.Add(new(c,color));
        vertices.Add(new(a,color));
        vertices.Add(new(c,color));
        vertices.Add(new(d,color));
    }
    private readonly record struct Window(int Left, int Right, int Bottom, int Top);
    private readonly Dictionary<RegionKey, Snapshot> snapshots = new();
    private readonly HashSet<Gap> drawnGaps = new();
    private readonly Dictionary<Binding, BoundMesh> boundMeshes = new();
    private readonly Dictionary<Binding, BoundMesh> exteriorMeshes = new();
    private VertexPositionColor[] oceanVertices = [];
    private bool refreshMeshes;
    private static BasicEffect? fillEffect;
    private IEnumerator<bool>? work;
    private PreviewConnectivity? published, pending;
    private IEnumerator<bool>? trace;
    private double nextTrace;
    private long revision;
    private AgentShape agent;
    private Window window;
    private Level? level;
    private int requested;
    private double refreshAt;
    private double nextWindowChange;
    internal static string Coverage => $"{primary.snapshots.Count + sea.snapshots.Count}/{primary.requested + sea.requested} regions, {primary.TriangleCount + sea.TriangleCount} triangles";
    private int TriangleCount => snapshots.Values.Sum(s => s.Vertices.Length / 3);

    internal static void Clear()
    {
        primary.Reset();
        sea.Reset();
    }

    internal static void DisposeRenderer()
    {
        Clear();
        fillEffect?.Dispose();
        fillEffect = null;
    }

    private void Reset()
    {
        work?.Dispose();
        trace?.Dispose();
        trace = null; pending = published = null; nextTrace = 0; revision = 0;
        work = null;
        snapshots.Clear();
        boundMeshes.Clear();
        exteriorMeshes.Clear();
        oceanVertices = [];
        refreshMeshes = false;
        requested = 0;
        refreshAt = 0;
        nextWindowChange = 0;
        level = null;
    }

    internal static void Update(Camera cam)
    {
        using var timing = new SimulationTime.Section();
        bool hasSea = NavigationWorld.Instance.SeaBounds.HasValue;
        primary.UpdateLayer(cam,NavigationWorld.Instance.CrewShape,hasSea ? 0.75 : 1.5);
        if (hasSea) { sea.UpdateLayer(cam,AgentShape.Swimmer(32,64),0.75); }
        else if (sea.level != null || sea.work != null || sea.requested != 0) { sea.Reset(); }
    }

    private void UpdateLayer(Camera cam, AgentShape shape, double budget)
    {
        var view = cam.WorldView;
        var margin = new Vector2(view.Width, view.Height) / 8;
        var min = RegionKey.Ocean(new Vector2(view.Left, view.Y - view.Height) - margin);
        var max = RegionKey.Ocean(new Vector2(view.Right, view.Y) + margin);
        var bounds = new Window(min.X, max.X, min.Y, max.Y);
        if (level != Level.Loaded || agent != shape) { Reset(); level = Level.Loaded; agent = shape; }
        long start = Stopwatch.GetTimestamp();
        if (NavigationWorld.Instance.Frozen && requested > 0)
        {
            if (published != null && !published.OriginStillOpen())
            {
                published = null;
                revision++;
            }
            if (pending is { HasOrigin: true } && !pending.OriginStillOpen())
            {
                trace?.Dispose();
                trace = null;
                pending = null;
            }
            if (trace == null && Timing.TotalTime >= nextTrace)
            {
                pending = new(shape);
                trace = pending.Trace().GetEnumerator();
            }
            while (trace != null && Stopwatch.GetElapsedTime(start).TotalMilliseconds < budget * 0.5)
            {
                if (trace.MoveNext()) { continue; }
                // A berth can be occupied, or a new clearance profile can have
                // no usable origin. Only a rooted flood can prove a disconnection.
                var completed = pending!.OriginStillOpen() ? pending : null;
                if (!ReferenceEquals(published,completed))
                {
                    revision++;
                    published = completed;
                }
                pending = null;
                trace.Dispose(); trace = null;
                nextTrace = Timing.TotalTime + 0.25;
            }
        }
        if ((bounds != window && Timing.TotalTime >= nextWindowChange) || (work == null && Timing.TotalTime >= refreshAt))
        {
            work?.Dispose();
            window = bounds;
            nextWindowChange = Timing.TotalTime + 0.2;
            work = Prepare(view, bounds, shape).GetEnumerator();
        }
        if (work == null) { return; }
        do
        {
            if (work.MoveNext()) { continue; }
            work.Dispose(); work = null;
            refreshAt = Timing.TotalTime + 0.25;
            break;
        } while (Stopwatch.GetElapsedTime(start).TotalMilliseconds < budget);
    }

    private IEnumerable<bool> Prepare(Rectangle view, Window bounds, AgentShape shape)
    {
        var connectivity = published;
        long version = revision;
        var keys = new List<RegionKey>();
        var minWorld = new Vector2(view.Left-view.Width/8,view.Y-view.Height-view.Height/8);
        var maxWorld = new Vector2(view.Right+view.Width/8,view.Y+view.Height/8);
        var padding = new Vector2(ExteriorObstacles.ShellMargin+Math.Max(shape.High.Length(),shape.Low.Length()));
        if (!ocean)
        {
            foreach (var surface in NavigationWorld.Instance.MovingSurfaces)
            { if (surface.Overlaps(minWorld-padding,maxWorld+padding)) { keys.Add(new(null,0,0,Surface:surface)); } }
            foreach (var sub in Submarine.Loaded)
            {
                if (ExteriorObstacles.IsFixedScene(sub)) { continue; }
                var r=sub.Borders; var p=sub.WorldPosition;
                float margin=ExteriorObstacles.ShellMargin+Math.Max(shape.High.Length(),shape.Low.Length());
                if (p.X+r.Right+margin>=view.Left-view.Width/8 && p.X+r.Left-margin<=view.Right+view.Width/8 &&
                    p.Y+r.Y+margin>=view.Y-view.Height-view.Height/8 && p.Y+r.Y-r.Height-margin<=view.Y+view.Height/8)
                { keys.Add(RegionKey.Shell(sub)); }
            }
            foreach (var h in Hull.HullList)
            {
                var r = h.WorldRect;
                if (r.Right >= view.Left - view.Width / 8 && r.Left <= view.Right + view.Width / 8 &&
                    r.Y >= view.Y - view.Height - view.Height / 8 && r.Y - r.Height <= view.Y + view.Height / 8)
                { keys.Add(RegionKey.Room(h)); }
            }
        }
        int tile = RegionKey.TileSize;
        if (ocean && NavigationWorld.Instance.SeaBounds is { } seaBounds)
        {
            for (int y = Math.Max(bounds.Bottom, seaBounds.Bottom); y <= Math.Min(bounds.Top, seaBounds.Top); y++)
                for (int x = Math.Max(seaBounds.Left,bounds.Left); x <= Math.Min(bounds.Right,seaBounds.Right); x++)
                { keys.Add(new(null, x, y)); }
        }
        var visible = keys.ToHashSet();
        foreach (var key in snapshots.Keys.Where(k => !visible.Contains(k)).ToArray())
        {
            snapshots.Remove(key);
            refreshMeshes = true;
        }
        requested = keys.Count;
        var center = new Vector2(view.Center.X, view.Y - view.Height / 2);
        float Distance(RegionKey key) => Vector2.DistanceSquared(center,
            key.Hull?.WorldPosition ?? key.Exterior?.WorldPosition ?? key.Surface?.Center ?? new Vector2((key.X + 0.5f) * tile, (key.Y + 0.5f) * tile));
        int Priority(RegionKey k) => !snapshots.TryGetValue(k, out var old) ? 0 : old.Region.Obsolete ? 1 : 2;
        var ordered = keys.OrderBy(Priority).ThenBy(Distance).ToArray();
        yield return true;
        var world = NavigationWorld.Instance;
        HashSet<FaceIsland>? editorDockingIslands = null;
        HashSet<FaceIsland>? editorCrouchIslands = null;
        AgentShape? crouch = ocean ? null : world.CrewCrouchShape;
        if (!world.Frozen && level == null && shape.Character)
        {
            editorDockingIslands = new();
            foreach (var _ in world.TraceDockingIslands(shape,editorDockingIslands)) { yield return true; }
            if (crouch is AgentShape editorCrouch)
            {
                editorCrouchIslands = new();
                foreach (var _ in world.TraceDockingIslands(editorCrouch,editorCrouchIslands)) { yield return true; }
            }
        }
        foreach (var key in ordered)
        {
            if (key.Frame?.Removed == true || key.Surface?.Active == false) { continue; }
            var region = world.Geometry(key, shape);
            yield return true;
            bool indoors = key.Hull != null;
            var origins = indoors ? null : world.PreviewOrigin(shape);
            var reached = new List<FaceIsland>();
            foreach (var island in region.Islands)
            {
                if (indoors)
                {
                    var face = island.Faces[0];
                    // Draw the same dock-reachable faces for every posture, including
                    // ordinary faces reached through a crouch-only passage.
                    if (VisibleForPreview(face,shape,editorDockingIslands) ||
                        crouch is AgentShape crouched && VisibleForPreview(face,crouched,editorCrouchIslands))
                    { reached.Add(island); }
                    continue;
                }
                if (world.Frozen && key.IsShell)
                {
                    if (origins?.Known.GetValueOrDefault(island) != true && !world.Reachable(island.Faces[0],shape)) { continue; }
                }
                else if (origins != null)
                {
                    foreach (var step in world.TraceToStart(island, shape, origins)) { yield return step; }
                    if (!origins.Known.GetValueOrDefault(island)) { continue; }
                }
                reached.Add(island);
            }
            if (region.Obsolete) { continue; }
            snapshots.TryGetValue(key, out var old);
            bool sameFaces = old != null && old.Region == region && reached.SequenceEqual(old.Islands);
            if (old != null)
            {
                if (sameFaces && old.Revision == version && old.BreachRevision == world.BreachRevision) { continue; }
                if (old.Vertices.Length != 0 && reached.Count == 0 && !world.PreviewCurrent(origins)) { continue; }
            }
            var vertices = new List<VertexPositionColor>();
            foreach (var island in reached)
            {
                foreach (var face in island.Faces)
                {
                    var color = FaceColor(face);
                    // The client flood clips mobile obstacles in open water. An
                    // interior dock-reachable face does not require a spawn seed.
                    IEnumerable<Vector2> points = connectivity == null || indoors
                        ? face.Vertices : connectivity.ReachableTriangles(face);
                    foreach (var point in points) { vertices.Add(new(new Vector3(point.X, -point.Y, 0), color)); }
                }
                yield return true;
            }
            long breachRevision = world.BreachRevision;
            var meshVertices = vertices.ToArray();
            VertexPositionColor[]? staticSwimFill = null;
            if (!indoors)
            {
                if (sameFaces && meshVertices.AsSpan().SequenceEqual(old!.Vertices))
                { staticSwimFill = old.StaticSwimFill; }
                else
                {
                    staticSwimFill = BuildExteriorFill(meshVertices);
                }
            }
            if (ocean)
            {
                snapshots[key] = new(region,reached.ToArray(),meshVertices,[],version,breachRevision)
                { StaticSwimFill = staticSwimFill };
                refreshMeshes = true;
                continue;
            }
            var connections = new Dictionary<Gap, Connection>();
            foreach (var island in reached)
            {
                if (island.Faces[0].Allows(shape))
                { CollectConnections(island,region,shape,editorDockingIslands,connections); }
                yield return true;
            }
            if (key.Hull != null && crouch is AgentShape crouchShape)
            {
                foreach (var island in reached)
                {
                    if (!VisibleForPreview(island.Faces[0],crouchShape,editorCrouchIslands)) { continue; }
                    CollectConnections(island,region,crouchShape,editorCrouchIslands,connections);
                    yield return true;
                }
            }
            snapshots[key] = new(region,reached.ToArray(),meshVertices,connections.Values.ToArray(),version,breachRevision)
            {
                StaticSwimFill = staticSwimFill,
                DryVertices = indoors ? (sameFaces ? old!.DryVertices : BuildDryFill(region,reached,meshVertices)) : null
            };
            refreshMeshes = true;
        }
    }

    private static VertexPositionColor[] BuildDryFill(Region region, List<FaceIsland> islands, VertexPositionColor[] meshVertices)
    {
        if (islands.Count == 0) { return []; }
        if (region.DryPreview is not { } dry)
        {
            var swim = legend[(int)MeshTag.Swim].Color;
            return meshVertices.Any(v => v.Color == swim) ? meshVertices.Where(v => v.Color != swim).ToArray() : meshVertices;
        }
        Vector2 offset = region.BakeOffset;
        Paths64? reachable = null;
        if (islands.Count != region.Islands.Count)
        {
            reachable = new();
            foreach (var island in islands)
            {
                foreach (var face in island.Faces)
                { reachable.Add(new(face.Vertices.Select(point => MeshMath.Pt(point - offset)))); }
            }
        }
        var vertices = new List<VertexPositionColor>();
        Append(dry.Walk, MeshTag.Walk);
        Append(dry.Climb, MeshTag.Ladder);
        Append(dry.Crouch, MeshTag.Crouch);
        return vertices.ToArray();

        void Append(Paths64 paths, MeshTag tag)
        {
            if (paths.Count == 0) { return; }
            if (reachable != null) { paths = Clipper.Intersect(paths,reachable,FillRule.NonZero); }
            Clipper.Triangulate(paths,out var triangles);
            foreach (var triangle in triangles)
            {
                var a = MeshMath.Vec(triangle[0]) + offset;
                var b = MeshMath.Vec(triangle[1]) + offset;
                var c = MeshMath.Vec(triangle[2]) + offset;
                var displayTag = tag == MeshTag.Walk && region.StairsAt((a + b + c) / 3) != null ? MeshTag.Stairs : tag;
                var color = legend[(int)displayTag].Color;
                vertices.Add(new(new(a.X,-a.Y,0),color));
                vertices.Add(new(new(b.X,-b.Y,0),color));
                vertices.Add(new(new(c.X,-c.Y,0),color));
            }
        }
    }

    private static bool VisibleForPreview(Face face, AgentShape shape, HashSet<FaceIsland>? editorDockingIslands)
    {
        if (!NavigationWorld.Instance.Frozen && face.Region.RequiresDockingAccess && editorDockingIslands != null)
        { return editorDockingIslands.Contains(face.Island); }
        return NavigationWorld.Instance.Reachable(face,shape);
    }

    private static void CollectConnections(FaceIsland island, Region region, AgentShape shape,
        HashSet<FaceIsland>? editorDockingIslands, Dictionary<Gap, Connection> connections)
    {
        var world = NavigationWorld.Instance;
        var binding = Binding.From(region);
        foreach (var face in island.Faces)
        {
            var from = region.ToWorld(face.Center);
            foreach (var exit in world.Crossings(face,shape,shape.Right - shape.Left,from,from))
            {
                var to = exit.To.Region;
                if ((exit.Gap ?? exit.ArrivalGap) is not Gap gap || Binding.From(to) != binding ||
                    connections.ContainsKey(gap) || to.Obsolete || !exit.To.Allows(shape) ||
                    gap.ConnectedWall == null && exit.To.Island != island &&
                        !VisibleForPreview(exit.To,shape,editorDockingIslands)) { continue; }
                Vector2 portal = region.ToLocal(exit.Via);
                var landing = to.ToLocal(exit.Landing);
                // A regular doorway can have both anchors directly on its border.
                // Reach into both linked faces so the connector has visible length.
                var start = exit.Action ? portal : Inset(face,portal);
                var end = exit.Action ? landing : Inset(exit.To,landing);
                connections.Add(gap,new(region,to,start,end,exit.Action ? null : portal,gap,exit.ArrivalGap,shape));
            }
        }

        static Vector2 Inset(Face face, Vector2 point)
        {
            var edge = face.Closest(point);
            var delta = face.Center - edge;
            return edge + delta * Math.Min(1,24 / Math.Max(1,delta.Length()));
        }
    }

    private static Color FaceColor(Face face)
    {
        var key = face.Region.Key;
        var tag = key.IsOcean ? MeshTag.Sea : key.Surface != null ? MeshTag.Terrain : key.Exterior != null ? MeshTag.Exterior :
            face.Mode switch
        {
            NavAction.Climb => MeshTag.Ladder,
            NavAction.Swim => MeshTag.Swim,
            NavAction.Crouch => MeshTag.Crouch,
            _ when face.Region.StairsAt(face.Center) != null => MeshTag.Stairs,
            _ => MeshTag.Walk
        };
        return legend[(int)tag].Color;
    }

    internal static void DrawLegend(SpriteBatch batch)
    {
        var font = GUIStyle.SmallFont;
        float screenWidth = batch.GraphicsDevice.Viewport.Width;
        const float padding = 8, swatch = 12, labelGap = 5, itemGap = 14;
        Span<Vector2> sizes = stackalloc Vector2[legend.Length];
        for (int i = 0; i < legend.Length; i++) { sizes[i] = font.MeasureString(legend[i].Label); }
        float y = padding;
        batch.Begin(SpriteSortMode.Deferred, BlendState.NonPremultiplied, samplerState: GUI.SamplerState);
        for (int first = 0; first < legend.Length;)
        {
            float width = padding * 2, height = swatch;
            int last = first;
            while (last < legend.Length)
            {
                float itemWidth = swatch + labelGap + sizes[last].X + (last == first ? 0 : itemGap);
                if (last > first && width + itemWidth > screenWidth - padding * 2) { break; }
                width += itemWidth;
                height = Math.Max(height, sizes[last++].Y);
            }
            float x = (screenWidth - width) / 2;
            GUI.DrawRectangle(batch, new Vector2(x, y), new Vector2(width, height + padding * 2), new Color(12, 18, 26, 210), true);
            x += padding;
            float center = y + padding + height / 2;
            for (int i = first; i < last; i++)
            {
                var (label, color) = legend[i];
                float swatchHeight = i == (int)MeshTag.Link ? 2 : swatch;
                GUI.DrawRectangle(batch, new Vector2(x, center - swatchHeight / 2),
                    new Vector2(swatch, swatchHeight), new Color(color.R, color.G, color.B), true);
                GUI.DrawString(batch, new Vector2(x + swatch + labelGap, center - sizes[i].Y / 2), label, Color.White, font: font);
                x += swatch + labelGap + sizes[i].X + itemGap;
            }
            y += height + padding * 2 + 2;
            first = last;
        }
        batch.End();
    }

    private void CollectMeshes()
    {
        if (!refreshMeshes) { return; }
        refreshMeshes = false;
        boundMeshes.Clear();
        exteriorMeshes.Clear();
        oceanVertices = snapshots.Values.Where(s => s.Region.Key.IsOcean).SelectMany(s => s.FillVertices).ToArray();
        foreach (var group in snapshots.Values.Where(s => !s.Region.Key.IsOcean && s.Vertices.Length > 0)
            .GroupBy(s => (Binding: Binding.From(s.Region), Interior: s.Region.Key.Hull != null)))
        {
            var parts = group.ToArray();
            var layer = group.Key.Interior ? boundMeshes : exteriorMeshes;
            layer.Add(group.Key.Binding, new(parts[0].Region, parts));
        }
    }

    internal static void DrawFill(GraphicsDevice device, Camera cam)
    {
        sea.CollectMeshes();
        primary.CollectMeshes();
        if (sea.oceanVertices.Length == 0 && primary.oceanVertices.Length == 0 &&
            primary.exteriorMeshes.Count == 0 && primary.boundMeshes.Count == 0) { return; }
        if (fillEffect == null || fillEffect.GraphicsDevice != device)
        {
            fillEffect?.Dispose();
            fillEffect = new BasicEffect(device) { VertexColorEnabled = true };
        }
        var oldBlend = device.BlendState;
        var oldRasterizer = device.RasterizerState;
        var oldDepth = device.DepthStencilState;
        try
        {
            device.BlendState = BlendState.NonPremultiplied;
            device.DepthStencilState = DepthStencilState.None;
            device.RasterizerState = RasterizerState.CullNone;
            fillEffect.View = cam.Transform;
            fillEffect.Projection = Matrix.CreateOrthographicOffCenter(0, cam.Resolution.X, cam.Resolution.Y, 0, -1, 1);
            sea.DrawMeshes(device, fillEffect);
            primary.DrawMeshes(device, fillEffect);
        }
        finally
        {
            device.BlendState = oldBlend;
            device.RasterizerState = oldRasterizer;
            device.DepthStencilState = oldDepth;
        }
    }

    private void DrawMeshes(GraphicsDevice device, BasicEffect effect)
    {
        DrawTriangles(device, effect, oceanVertices, Matrix.Identity, oceanVertices.Length);
        DrawBoundMeshes(device, effect, exteriorMeshes);
        DrawBoundMeshes(device, effect, boundMeshes);
    }

    private static void DrawBoundMeshes(GraphicsDevice device, BasicEffect effect, Dictionary<Binding, BoundMesh> meshes)
    {
        foreach (var mesh in meshes.Values)
        {
            var region = mesh.Frame;
            if (region.Key.Frame?.Removed == true || region.Key.Surface?.Active == false) { continue; }
            var surface = region.Key.Surface;
            var position = region.FixedRoom ? Vector2.Zero : surface?.Position ?? region.Key.Frame?.DrawPosition ?? Vector2.Zero;
            var matrix = Matrix.CreateTranslation(position.X, -position.Y, 0);
            if (surface != null) { matrix = Matrix.CreateRotationZ(-surface.Body.Rotation) * matrix; }
            var fill = mesh.PrepareFill();
            DrawTriangles(device, effect, fill.Array!, matrix, fill.Count, fill.Offset);
        }
    }

    private static void DrawTriangles(GraphicsDevice device, BasicEffect effect, VertexPositionColor[] vertices, Matrix world, int count, int offset = 0)
    {
        if (count == 0) { return; }
        effect.World = world;
        effect.CurrentTechnique.Passes[0].Apply();
        device.DrawUserPrimitives(PrimitiveType.TriangleList, vertices, offset, count / 3);
    }

    internal static void DrawConnections(SpriteBatch batch, Camera cam)
    {
        float width = 1 / cam.Zoom;
        primary.DrawConnectionLayer(batch,width);
    }

    private void DrawConnectionLayer(SpriteBatch batch,float width)
    {
        long breachRevision = NavigationWorld.Instance.BreachRevision;
        drawnGaps.Clear();
        foreach (var snapshot in snapshots.Values)
        {
            foreach (var link in snapshot.Connections)
            {
                var gap = link.Gap;
                if (!Present(link.From) || !Present(link.To) ||
                    !NavigationWorld.Usable(gap,0,link.Shape) ||
                    gap.ConnectedWall != null && snapshot.BreachRevision != breachRevision ||
                    link.ArrivalGap is Gap arrival && arrival != gap && !NavigationWorld.Usable(arrival,0,link.Shape) ||
                    !drawnGaps.Add(gap))
                { continue; }
                Vector2 start = DrawPoint(link.From,link.Start), end = DrawPoint(link.To,link.End);
                if (link.Joint is Vector2 joint)
                {
                    var mid = DrawPoint(link.From,joint);
                    DrawConnection(batch,start,mid,width);
                    DrawConnection(batch,mid,end,width);
                }
                else { DrawConnection(batch,start,end,width); }
            }
        }

        static bool Present(Region r) => !r.Obsolete && r.Key.Hull?.Removed != true &&
            r.Key.Frame?.Removed != true && r.Key.Surface?.Active != false;
        static Vector2 DrawPoint(Region r,Vector2 point)
        {
            var p = r.Key.Surface != null ? r.ToWorld(point) :
                point + (r.FixedRoom ? Vector2.Zero : r.Key.Frame?.DrawPosition ?? Vector2.Zero);
            return new(p.X,-p.Y);
        }
    }

    private static void DrawConnection(SpriteBatch batch,Vector2 a,Vector2 b,float width) =>
        GUI.DrawLine(batch,a,b,legend[(int)MeshTag.Link].Color,width:width);

}
