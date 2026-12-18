using System.Diagnostics;
using Barotrauma;
using Microsoft.Xna.Framework;
using Microsoft.Xna.Framework.Graphics;

namespace PathFindingOverhaul;

// Incremental, camera-local snapshots. Geometry and movement belong to NavigationWorld.
internal sealed partial class MeshPreview(bool ocean)
{
    private static readonly MeshPreview primary = new(false), sea = new(true);
    private sealed record Snapshot(Region Region, VertexPositionColor[] Vertices,
        Connection[] Connections, VerticalMarker[] VerticalMarkers, long BreachRevision,
        FaceIsland[] Islands, float Waterline, Rejection[]? Rejected);

    private readonly record struct Batch(Region Frame, VertexPositionColor[] Vertices);
    private readonly List<Batch> batches = [];
    private static int markerRevision;
    private readonly record struct Window(int Left, int Right, int Bottom, int Top);
    private readonly Dictionary<RegionKey, Snapshot> snapshots = new();
    private bool refreshMeshes;
    private static BasicEffect? fillEffect;
    private IEnumerator<bool>? work;
    private PreviewConnectivity? published, pending;
    private IEnumerator<bool>? trace;
    private double nextTrace;
    private AgentShape agent;
    private Window window;
    private Level? level;
    private int requested;
    private double refreshAt;
    private double nextWindowChange;
    internal static AgentShape Profile => primary.agent;
#if DEBUG
    internal static string Coverage => $"{primary.snapshots.Count + sea.snapshots.Count}/{primary.requested + sea.requested} regions, {primary.TriangleCount + sea.TriangleCount} triangles";
    private int TriangleCount => snapshots.Values.Sum(s => s.Vertices.Length / 3);
#endif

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
        trace = null; pending = published = null; nextTrace = 0;
        work = null;
        snapshots.Clear();
        batches.Clear();
        drawnGaps.Clear();
        refreshMeshes = false;
        requested = 0;
        refreshAt = 0;
        nextWindowChange = 0;
        level = null;
        agent = default;
    }

    internal static void Update(Camera cam, Character? selected)
    {
        using var timing = new SimulationTime.Section();
        if (markerRevision != NavigationMarkers.Revision) { Clear(); markerRevision = NavigationMarkers.Revision; }
        var world = NavigationWorld.Instance;
        if (!world.Frozen && Screen.Selected is not SubEditorScreen) { Clear(); return; }
        // Unselected NavMesh Draw uses the human prefab's standing collider.
        var shape = selected is { IsDead: false, AIController: { } ai } ? AgentShape.ForCharacter(ai) : world.CrewShape;
        bool hasSea = world.SeaBounds.HasValue;
        primary.UpdateLayer(cam, shape, hasSea ? 1 : 1.5);
        if (hasSea) { sea.UpdateLayer(cam, shape, 0.5); }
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
        if (!ocean && NavigationWorld.Instance.Frozen && (requested > 0 || sea.requested > 0))
        {
            if (published != null && !published.OriginStillOpen())
            {
                published = null;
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
                published = pending!.OriginStillOpen() ? pending : null;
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
        var connectivity = primary.published;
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
        float Distance(RegionKey key) => Vector2.DistanceSquared(center, key.WorldCenter);
        int Priority(RegionKey k) => !snapshots.TryGetValue(k, out var old) ? 0 : old.Region.Obsolete ? 1 : 2;
        var ordered = keys.OrderBy(Priority).ThenBy(Distance).ToArray();
        yield return true;
        var world = NavigationWorld.Instance;
        HashSet<FaceIsland>? editorDockingIslands = null;
        HashSet<FaceIsland>? editorCrouchIslands = null;
        AgentShape? crouch = ocean ? null : shape.Crouching();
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
            if (region.Key != key)
            {
                refreshMeshes |= snapshots.Remove(key);
                continue;
            }
            yield return true;
            bool indoors = key.Hull != null;
            var origins = indoors ? null : world.PreviewOrigin(shape);
            var reached = new List<FaceIsland>();
            foreach (var island in region.Islands)
            {
                if (indoors)
                {
                    if (island.Faces.Any(face => VisibleForPreview(face,shape,editorDockingIslands))) { reached.Add(island); }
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
            int standingCount = reached.Count;
            if (indoors && crouch is AgentShape crouched)
            {
                foreach (var island in world.Geometry(key,crouched).Islands)
                {
                    if (island.Faces.Any(face => VisibleForPreview(face,crouched,editorCrouchIslands))) { reached.Add(island); }
                }
            }
            if (region.Obsolete || !indoors && origins != null && !world.PreviewCurrent(origins)) { continue; }
            long breachRevision = world.BreachRevision;
            float waterline = NavigationHeatmap.Waterline(region);
            snapshots.TryGetValue(key, out var previous);
            // Static room samples survive connectivity refreshes. Doors and breaches
            // still refresh independently, even when the fill has not changed.
            bool reuse = indoors && previous != null && previous.Region == region &&
                !NavigationMarkers.HasRules && region.Switches.Count == 0 &&
                !reached.Any(island => island.Faces.Any(face => face.Floor != null)) &&
                waterline == previous.Waterline && reached.SequenceEqual(previous.Islands);
            var vertices = reuse ? previous!.Vertices : NavigationHeatmap.Build(region, reached, standingCount, shape,
                indoors ? crouch : null, indoors ? null : connectivity, waterline);
            yield return true;
            var links = new Dictionary<Gap, Connection>();
            if (indoors)
            {
                for (int i = 0; i < reached.Count; i++)
                {
                    if (i < standingCount) { CollectConnections(reached[i],shape,editorDockingIslands,links); }
                    else if (crouch is AgentShape low) { CollectConnections(reached[i],low,editorCrouchIslands,links); }
                    yield return true;
                }
            }
            if (region.Obsolete || key.Frame?.Removed == true) { continue; }
            var visibleIslands = reuse ? previous!.Islands : indoors ? reached.ToArray() : [];
            if (reached.Count > standingCount) { reached.RemoveRange(standingCount,reached.Count-standingCount); }
            var vertical = indoors ? CollectVerticalMarkers(region, reached, shape).ToArray() : [];
            if (previous == null || previous.Region != region ||
                !vertices.AsSpan().SequenceEqual(previous.Vertices)) { refreshMeshes = true; }
            else { vertices = previous.Vertices; }
            snapshots[key] = new(region, vertices, links.Values.ToArray(), vertical, breachRevision,
                visibleIslands, waterline, !ShowInvalid || !indoors ? null : reuse ? previous!.Rejected :
                    region.DiagnoseSupports(shape,visibleIslands));
        }
    }

    private static bool VisibleForPreview(Face face, AgentShape shape, HashSet<FaceIsland>? editorDockingIslands)
    {
        if (!face.Allows(shape)) { return false; }
        if (!NavigationWorld.Instance.Frozen && face.Region.RequiresDockingAccess && editorDockingIslands != null)
        { return editorDockingIslands.Contains(face.Island); }
        return NavigationWorld.Instance.Reachable(face,shape);
    }

    private void CollectMeshes()
    {
        if (!refreshMeshes) { return; }
        refreshMeshes = false;
        batches.Clear();
        // Draw sea, exterior, then rooms. Combine only geometry with the same transform.
        foreach (var group in snapshots.Values.Where(s => s.Vertices.Length > 0 && !s.Region.Obsolete)
            .GroupBy(s => (s.Region.Key.Frame, s.Region.Key.Surface, s.Region.FixedRoom, Interior: s.Region.Key.Hull != null))
            .OrderBy(g => g.Key.Interior))
        {
            batches.Add(new(group.First().Region, group.SelectMany(s => s.Vertices).ToArray()));
        }
    }

    internal static void DrawFill(GraphicsDevice device, Camera cam)
    {
        sea.CollectMeshes();
        primary.CollectMeshes();
        if (sea.batches.Count == 0 && primary.batches.Count == 0) { return; }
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
        foreach (var mesh in batches)
        {
            var region = mesh.Frame;
            if (region.Key.Frame?.Removed == true || region.Key.Surface?.Active == false) { continue; }
            var surface = region.Key.Surface;
            var position = region.FixedRoom ? Vector2.Zero : surface?.Position ?? region.Key.Frame?.DrawPosition ?? Vector2.Zero;
            var matrix = Matrix.CreateTranslation(position.X, -position.Y, 0);
            if (surface != null) { matrix = Matrix.CreateRotationZ(-surface.Body.Rotation) * matrix; }
            effect.World = matrix;
            effect.CurrentTechnique.Passes[0].Apply();
            device.DrawUserPrimitives(PrimitiveType.TriangleList, mesh.Vertices, 0, mesh.Vertices.Length / 3);
        }
    }
}
