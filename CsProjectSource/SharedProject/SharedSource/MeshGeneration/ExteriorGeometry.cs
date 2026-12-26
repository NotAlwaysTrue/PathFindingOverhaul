using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Items.Components;
using Clipper2Lib;
using FarseerPhysics;
using Microsoft.Xna.Framework;
using Voronoi2;

namespace PathFindingOverhaul;

internal sealed partial class Region
{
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
