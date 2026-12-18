using System.Buffers;
using Barotrauma;
using Microsoft.Xna.Framework;
using Microsoft.Xna.Framework.Graphics;

namespace PathFindingOverhaul;

// Keep a primary color for the legend and expose the full set to custom markers.
// Sample in the region frame so moving submarines don't shimmer against a world grid.
internal static class NavigationHeatmap
{
    internal static float Waterline(Region region)
    {
        if (region.Key.Hull is not { WaterVolume: > 0 } hull) { return float.NegativeInfinity; }
        var rect = hull.Rect;
        float bottom = rect.Y - rect.Height;
        float y = Screen.Selected is SubEditorScreen
            ? bottom + hull.WaterVolume / Math.Max(1, rect.Width)
            : region.ToLocal(new(0, hull.WorldSurface)).Y - region.BakeOffset.Y;
        return MathF.Round(Math.Clamp(y, bottom, rect.Y) + region.BakeOffset.Y);
    }

    internal static NavTag LiveTags(Face face,Character? actor) =>
        face.Supported(actor) ? face.Tags : face.Tags & ~NavTag.Walk;

    internal static VertexPositionColor[] Build(Region region, List<FaceIsland> islands, int standingCount,
        AgentShape standing, AgentShape? crouch, PreviewConnectivity? connectivity, float waterline)
    {
        if (islands.Count == 0) { return []; }
        var key = region.Key;
        int size = key.IsOcean ? 32 : key.Hull == null ? 16 : 4;
        Vector2 min = new(float.PositiveInfinity), max = new(float.NegativeInfinity);
        foreach (var island in islands)
        foreach (var face in island.Faces)
        foreach (var vertex in face.Vertices)
        {
            min = Vector2.Min(min, vertex);
            max = Vector2.Max(max, vertex);
        }
        // The editor changes water volume without advancing the simulation.
        bool editorWater = Screen.Selected is SubEditorScreen && float.IsFinite(waterline);
        if (editorWater && key.Hull is Hull room)
        {
            var r = room.Rect;
            min = Vector2.Min(min, new Vector2(r.Left, r.Y - r.Height) + region.BakeOffset);
            max = Vector2.Max(max, new Vector2(r.Right + region.BakeOffset.X, waterline));
        }
        // Bound temporary memory for oversized modded rooms and mobile terrain.
        while ((max.X - min.X) / size > 2048 || (max.Y - min.Y) / size > 2048) { size *= 2; }
        int width = Math.Max(1, (int)MathF.Ceiling((max.X - min.X) / size));
        int height = Math.Max(1, (int)MathF.Ceiling((max.Y - min.Y) / size));
        var cells = ArrayPool<byte>.Shared.Rent(width * height);
        var samples = NavigationMarkers.HasRules ? ArrayPool<NavTag>.Shared.Rent(width * height) : null;
        var clear = new List<Portal>();
        try
        {
            Array.Clear(cells, 0, width * height);
            for (int i = 0; i < islands.Count; i++)
            foreach (var face in islands[i].Faces)
            {
                if (key.Hull == null && connectivity != null)
                {
                    foreach (var (a, b, c) in connectivity.ReachableTriangles(face))
                    { PaintTriangle(face, a, b, c, false); }
                }
                else { PaintTriangle(face, face.Vertices[0], face.Vertices[1], face.Vertices[2], i >= standingCount); }
            }
            if (editorWater && key.Hull != null)
            {
                for (int y = 0; y < height && CenterY(y) < waterline; y++)
                { PaintSpan(region, y, min.X, max.X, standing, NavAction.Swim, NavTag.Swim, fillEmpty:true); }
            }
            return Compress();
        }
        finally
        {
            ArrayPool<byte>.Shared.Return(cells);
            if (samples != null) { ArrayPool<NavTag>.Shared.Return(samples); }
        }

        float CenterY(int y) => Math.Min(min.Y + (y + 0.5f) * size, (min.Y + y * size + max.Y) * 0.5f);
        float CenterX(int x) => Math.Min(min.X + (x + 0.5f) * size, (min.X + x * size + max.X) * 0.5f);

        void PaintTriangle(Face face, Vector2 a, Vector2 b, Vector2 c, bool lowLayer)
        {
            int first = Math.Max(0, (int)((Math.Min(a.Y, Math.Min(b.Y, c.Y)) - min.Y) / size));
            float top = Math.Max(a.Y, Math.Max(b.Y, c.Y));
            for (int y = first; y < height && CenterY(y) <= top; y++)
            {
                float at = CenterY(y);
                float left = float.PositiveInfinity, right = float.NegativeInfinity;
                Edge(a, b); Edge(b, c); Edge(c, a);
                if (right <= left) { continue; }
                // Only indoor water changes with the live waterline. Preserve every
                // underlying support when the deck floods or drains.
                var tags = LiveTags(face,standing.Actor);
                if (key.Hull != null)
                {
                    tags = at < waterline ? tags | NavTag.Swim : tags & ~NavTag.Swim;
                }
                if (!lowLayer && Face.Allows(tags,standing))
                { PaintSpan(face.Region, y, left, right, standing, Face.Posture(tags), tags); }
                if (lowLayer && crouch is AgentShape { Walk: true } low &&
                    (tags & (NavTag.Walk | NavTag.Swim)) == NavTag.Walk)
                { PaintSpan(face.Region, y, left, right, low, NavAction.Crouch, tags); }

                void Edge(Vector2 p, Vector2 q)
                {
                    if (p.Y == q.Y || at < Math.Min(p.Y, q.Y) || at > Math.Max(p.Y, q.Y)) { return; }
                    float x = MathHelper.Lerp(p.X, q.X, (at - p.Y) / (q.Y - p.Y));
                    left = Math.Min(left, x);
                    right = Math.Max(right, x);
                }
            }
        }

        void PaintSpan(Region layer, int y, float left, float right, AgentShape shape, NavAction mode, NavTag tags,
            bool fillEmpty = false)
        {
            float at = CenterY(y);
            var mark = NavigationMarkers.MeshMark(tags,mode);
            var line = new Portal(region.ToWorld(new(left, at)), region.ToWorld(new(right, at)));
            layer.ClearParts(line, shape, mode, clear);
            foreach (var part in clear)
            {
                float lo = region.ToLocal(part.A).X, hi = region.ToLocal(part.B).X;
                int start = Math.Max(0, (int)((lo - min.X) / size));
                for (int x = start; x < width && CenterX(x) <= hi; x++)
                {
                    if (CenterX(x) < lo) { continue; }
                    int index = y * width + x;
                    if (cells[index] != 0 && (shape.Crouches || fillEmpty)) { continue; }
                    cells[index] = (byte)(1 + (int)mark);
                    if (samples != null) { samples[index] = tags; }
                }
            }
        }

        VertexPositionColor[] Compress()
        {
            var output = new List<VertexPositionColor>();
            var previous = new Dictionary<(int, int, Color), int>();
            for (int y = 0; y < height; y++)
            {
                for (int x = 0; x < width;)
                {
                    byte value = cells[y * width + x];
                    if (value == 0) { x++; continue; }
                    int first = x++;
                    var mark = (NavigationMark)(value - 1);
                    var color = ColorAt(first, y, mark);
                    while (x < width && cells[y * width + x] == value &&
                        (samples == null || ColorAt(x, y, mark) == color)) { x++; }
                    var run = (first, x, color);
                    float bottom = -(min.Y + y * size), top = -Math.Min(max.Y, min.Y + (y + 1) * size);
                    float left = min.X + first * size, right = Math.Min(max.X, min.X + x * size);
                    VertexPositionColor a = new(new(left, top, 0), color), b = new(new(right, top, 0), color);
                    if (previous.TryGetValue(run, out int index) && output[index].Position.Y == bottom)
                    {
                        output[index] = output[index + 3] = a;
                        output[index + 1] = b;
                        continue;
                    }
                    previous[run] = output.Count;
                    VertexPositionColor c = new(new(right, bottom, 0), color);
                    output.Add(a); output.Add(b); output.Add(c);
                    output.Add(a); output.Add(c); output.Add(new(new(left, bottom, 0), color));
                }
            }
            return output.ToArray();
        }

        Color ColorAt(int x, int y, NavigationMark mark)
        {
            var position = region.ToWorld(new(CenterX(x), CenterY(y)));
            var color = NavigationMarkers.Resolve(new NavigationSample(NavigationLayer.Mesh, mark, position, key.Hull,
                RequiresCrouch: mark == NavigationMark.Crouch) { Tags = samples?[y * width + x] ?? NavTag.None }).Color;
            color.A = (byte)(color.A * (key.IsOcean ? 42 : key.IsShell ? 76 : 158) / 255);
            return color;
        }
    }
}
