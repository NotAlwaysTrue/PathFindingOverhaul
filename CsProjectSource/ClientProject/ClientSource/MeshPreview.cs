using System.Diagnostics;
using Barotrauma;
using Microsoft.Xna.Framework;
using Microsoft.Xna.Framework.Graphics;

namespace PathFindingRework;

internal sealed class MeshPreview
{
    private enum Scope { All, Vessels, Sea }
    private static readonly MeshPreview primary = new(), sea = new();
    private Scope scope;
    private readonly record struct Line(Vector2 Start, Vector2 End, float Angle, float Length, bool Stair, bool BlockedOnly,bool Downstream);
    private sealed record Snapshot(Region Region, FaceIsland[] Islands, Line[] Lines,long Revision);
    private readonly record struct Window(int Left, int Right, int Bottom, int Top);
    private readonly Dictionary<RegionKey, Snapshot> snapshots = new();
    private readonly List<(float Start,float End)> blockedSpans = new();
    private IEnumerator<bool>? work;
    private PreviewConnectivity? published, pending;
    private IEnumerator<bool>? trace;
    private double nextTrace;
    private long revision;
    private long firstRootedRevision;
    private AgentShape agent;
    private Window window;
    private Level? level;
    private int requested;
    private double refreshAt;
    private double nextWindowChange;
    internal static string Coverage => $"{primary.snapshots.Count + sea.snapshots.Count}/{primary.requested + sea.requested} regions, {primary.EdgeCount + sea.EdgeCount} edges";
    private int EdgeCount => snapshots.Values.Sum(s => s.Lines.Length);

    internal static void Clear()
    {
        primary.Reset();
        sea.Reset();
    }

    private void Reset()
    {
        work?.Dispose();
        trace?.Dispose();
        trace = null; pending = published = null; nextTrace = 0; revision = firstRootedRevision = 0;
        work = null;
        snapshots.Clear();
        requested = 0;
        refreshAt = 0;
        nextWindowChange = 0;
        level = null;
    }

    internal static void Update(Camera cam, AgentShape shape)
    {
        using var timing = new SimulationTime.Section();
        if (sea.level != null || sea.work != null || sea.requested != 0) { sea.Reset(); }
        primary.UpdateLayer(cam,shape,Scope.All,1.5);
    }

    internal static void UpdateDefault(Camera cam)
    {
        using var timing = new SimulationTime.Section();
        bool hasSea = Level.Loaded != null || NavigationWorld.Instance.IsEditorTest;
        primary.UpdateLayer(cam,NavigationWorld.Instance.CrewShape,Scope.Vessels,hasSea ? 0.75 : 1.5);
        if (hasSea) { sea.UpdateLayer(cam,AgentShape.Swimmer(32,64),Scope.Sea,0.75); }
        else if (sea.level != null || sea.work != null || sea.requested != 0) { sea.Reset(); }
    }

    private void UpdateLayer(Camera cam, AgentShape shape, Scope visible, double budget)
    {
        var view = cam.WorldView;
        var margin = new Vector2(view.Width, view.Height) / 8;
        var min = RegionKey.Ocean(new Vector2(view.Left, view.Y - view.Height) - margin);
        var max = RegionKey.Ocean(new Vector2(view.Right, view.Y) + margin);
        var bounds = new Window(min.X, max.X, min.Y, max.Y);
        if (level != Level.Loaded || agent != shape || scope != visible) { Reset(); level = Level.Loaded; agent = shape; scope = visible; }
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
                    if (published == null && completed != null) { firstRootedRevision = revision; }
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
        if (scope != Scope.Vessels)
        {
            foreach (var surface in NavigationWorld.Instance.MovingSurfaces)
            { if (surface.Overlaps(minWorld-padding,maxWorld+padding)) { keys.Add(new(null,0,0,Surface:surface)); } }
        }
        if (scope != Scope.Sea && shape.Character)
        {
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
        if (scope != Scope.Vessels && NavigationWorld.Instance.SeaBounds is { } seaBounds)
        {
            for (int y = Math.Max(bounds.Bottom, seaBounds.Bottom); y <= Math.Min(bounds.Top, seaBounds.Top); y++)
                for (int x = Math.Max(seaBounds.Left,bounds.Left); x <= Math.Min(bounds.Right,seaBounds.Right); x++)
                { keys.Add(new(null, x, y)); }
        }
        var visible = keys.ToHashSet();
        foreach (var key in snapshots.Keys.Where(k => !visible.Contains(k)).ToArray()) { snapshots.Remove(key); }
        requested = keys.Count;
        var center = new Vector2(view.Center.X, view.Y - view.Height / 2);
        float Distance(RegionKey key) => Vector2.DistanceSquared(center,
            key.Hull?.WorldPosition ?? key.Exterior?.WorldPosition ?? key.Surface?.Center ?? new Vector2((key.X + 0.5f) * tile, (key.Y + 0.5f) * tile));
        int Priority(RegionKey k) => !snapshots.TryGetValue(k, out var old) ? 0 : old.Region.Obsolete ? 1 : 2;
        var ordered = keys.OrderBy(Priority).ThenBy(Distance).ToArray();
        yield return true;
        var world = NavigationWorld.Instance;
        foreach (var key in ordered)
        {
            if (key.Frame?.Removed == true || key.Surface?.Active == false) { continue; }
            var region = world.Geometry(key, shape);
            yield return true;
            var origins = world.PreviewOrigin(shape);
            var reached = new List<FaceIsland>();
            foreach (var island in region.Islands)
            {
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
            if (snapshots.TryGetValue(key, out var old))
            {
                if (old.Region == region && old.Revision == version && reached.SequenceEqual(old.Islands)) { continue; }
                if (old.Lines.Length != 0 && reached.Count == 0 && !world.PreviewCurrent(origins)) { continue; }
            }
            var edges = new Dictionary<Portal,bool>();
            var full = new HashSet<Portal>();
            var partial = new Dictionary<Portal,List<(float Start,float End)>>();
            foreach (var island in key.IsShell ? region.Islands : reached)
            {
                bool reachable = !key.IsShell || reached.Contains(island);
                foreach (var f in island.Faces)
                    for (int i = 0; i < 3; i++)
                    {
                        Vector2 a = f.Vertices[i], b = f.Vertices[(i + 1) % 3];
                        var edge = a.X < b.X || (a.X == b.X && a.Y < b.Y) ? new Portal(a,b) : new Portal(b,a);
                        if (reachable) { edges[edge] = true; } else { edges.TryAdd(edge,false); }
                        if (!reachable || connectivity == null || full.Contains(edge)) { continue; }
                        if (connectivity.AllPartsReached(f)) { full.Add(edge); continue; }
                        if (!partial.TryGetValue(edge,out var spans)) { partial[edge] = spans = []; }
                        connectivity.OpenSpans(f,edge,spans);
                    }
            }
            // Publish only after all islands and edges are ready. Draw keeps the
            // previous immutable snapshot throughout invalidation and construction.
            Line MakeLine(Portal e,bool stair,bool blockedOnly = false,bool downstream = false)
            {
                var d = e.B - e.A;
                return new Line(new(e.A.X, -e.A.Y),e.B,MathF.Atan2(-d.Y, d.X), d.Length(), stair,blockedOnly,downstream);
            }
            var lines = edges.Select(e => MakeLine(e.Key,false,!e.Value)).ToList();
            foreach (var (edge,spans) in partial)
            {
                if (full.Contains(edge)) { continue; }
                spans.Sort();
                float openEnd=0;
                void Block(float a,float b)
                {
                    if (a<b) { lines.Add(MakeLine(new(Vector2.Lerp(edge.A,edge.B,a),Vector2.Lerp(edge.A,edge.B,b)),false,downstream:true)); }
                }
                foreach (var (a,b) in spans) { Block(openEnd,a); openEnd=Math.Max(openEnd,b); }
                Block(openEnd,1);
            }
            foreach (var (_,run) in region.StairRuns)
                foreach (var island in reached)
                    foreach (var face in island.Faces)
                    {
                        if (face.Clip(run.A,run.B,out float a,out float b) && b-a > 0.0001f)
                        { lines.Add(MakeLine(new(Vector2.Lerp(run.A,run.B,a),Vector2.Lerp(run.A,run.B,b)),true)); }
                    }
            snapshots[key] = new(region, reached.ToArray(), lines.ToArray(),version);
        }
    }

    internal static void Draw(SpriteBatch batch, Camera cam)
    {
        float width = Math.Max(1, 1 / cam.Zoom);
        sea.DrawLayer(batch,width);
        primary.DrawLayer(batch,width);
    }

    private void DrawLayer(SpriteBatch batch, float width)
    {
        foreach (var snapshot in snapshots.Values)
        {
            var region = snapshot.Region;
            if (region.Key.Frame?.Removed == true || region.Key.Surface?.Active == false || snapshot.Lines.Length == 0) { continue; }
            DrawRegion(batch, snapshot, width);
        }
    }

    private void DrawRegion(SpriteBatch batch, Snapshot snapshot, float width)
    {
        var region = snapshot.Region;
        var color = Color.Turquoise * 0.45f;
        var texture = GUI.WhiteTexture;
        var p = region.FixedRoom ? Vector2.Zero : region.Key.Frame?.DrawPosition ?? Vector2.Zero;
        var offset = new Vector2(p.X, -p.Y);
        foreach (var line in snapshot.Lines)
        {
            if (line.Downstream && (published == null || snapshot.Revision < firstRootedRevision)) { continue; }
            var start = new Vector2(line.Start.X,-line.Start.Y);
            var worldStart = region.ToWorld(start);
            var drawStart = region.Key.Surface == null ? line.Start+offset : new Vector2(worldStart.X,-worldStart.Y);
            float angle = line.Angle - (region.Key.Surface?.Body.Rotation ?? 0);
            if (!line.BlockedOnly)
            {
                batch.Draw(texture, drawStart, null, line.Downstream ? Color.OrangeRed : line.Stair ? Color.Orange : color, angle, new Vector2(0, 0.5f),
                    new Vector2(line.Length, line.Stair ? width * 2 : width), SpriteEffects.None, 0);
            }
            if (region.Key.Hull != null || line.Downstream) { continue; }
            blockedSpans.Clear();
            var worldEnd = region.ToWorld(line.End);
            if (!ExteriorObstacles.SegmentBlocked(region.Key,worldStart,worldEnd,agent,spans:blockedSpans)) { continue; }
            blockedSpans.Sort();
            for (int i=0; i<blockedSpans.Count; i++)
            {
                var (a,b) = blockedSpans[i];
                while (i+1 < blockedSpans.Count && blockedSpans[i+1].Start <= b)
                { b = Math.Max(b,blockedSpans[++i].End); }
                var delta = (worldEnd-worldStart)*a;
                batch.Draw(texture,drawStart+new Vector2(delta.X,-delta.Y),null,Color.OrangeRed,angle,new Vector2(0,0.5f),
                    new Vector2(Math.Max(width,(b-a)*line.Length),width),SpriteEffects.None,0);
            }
        }
        foreach (var ladder in region.Ladders)
        {
                if (ladder.Item.IsHidden || ladder.Item.Removed) { continue; }
            var pos = ladder.Item.DrawPosition;
            var top = new Vector2(pos.X, -pos.Y - ladder.Item.Rect.Height / 2f);
            batch.Draw(texture, top, null, Color.Gold, 0, Vector2.Zero,
                new Vector2(2 * width, ladder.Item.Rect.Height), SpriteEffects.None, 0);
        }
    }
}
