using System.Runtime.CompilerServices;
using Barotrauma;
using Microsoft.Xna.Framework;
using Voronoi2;

namespace PathFindingOverhaul;

// A tunnel owns its generated path cells, including the cells added when widening it.
// Share candidates across all moving frames, but test the actual world point each time.
internal sealed class TunnelIndex
{
    private static readonly ConditionalWeakTable<List<Level.Tunnel>,TunnelIndex> indexes = new();
    private readonly Dictionary<RegionKey,List<Entry>> tiles = [];

    private readonly record struct Entry(Level.Tunnel Tunnel, VoronoiCell Cell, Vector2 Min, Vector2 Max)
    {
        internal bool Contains(Vector2 world)
        {
            if (world.X < Min.X || world.Y < Min.Y || world.X > Max.X || world.Y > Max.Y) { return false; }
            if (Cell.IsPointInside(world)) { return true; }
            // Vanilla also puts waypoints on shared edges, which IsPointInside excludes.
            var local = world - Cell.Translation;
            foreach (var edge in Cell.Edges)
            {
                var p = MeshMath.Closest(edge.Point1,edge.Point2,local);
                if (Vector2.DistanceSquared(local,p) <= 0.0001f) { return true; }
            }
            return false;
        }
    }

    private TunnelIndex(List<Level.Tunnel> tunnels)
    {
        foreach (var tunnel in tunnels)
        foreach (var cell in tunnel.Cells)
        {
            if (cell.Edges.Count < 3) { continue; }
            var min = new Vector2(float.PositiveInfinity);
            var max = new Vector2(float.NegativeInfinity);
            foreach (var edge in cell.Edges)
            {
                min = Vector2.Min(min,Vector2.Min(edge.Point1,edge.Point2));
                max = Vector2.Max(max,Vector2.Max(edge.Point1,edge.Point2));
            }
            var entry = new Entry(tunnel,cell,min + cell.Translation,max + cell.Translation);
            var lo = RegionKey.Ocean(entry.Min);
            var hi = RegionKey.Ocean(entry.Max);
            for (int x = lo.X; x <= hi.X; x++)
            for (int y = lo.Y; y <= hi.Y; y++)
            {
                var key = new RegionKey(null,x,y);
                if (!tiles.TryGetValue(key,out var list)) { tiles.Add(key,list = []); }
                list.Add(entry);
            }
        }
    }

    internal static Level.Tunnel? Find(List<Level.Tunnel> tunnels, Vector2 world, Level.Tunnel? required = null)
    {
        var index = indexes.GetValue(tunnels,static list => new TunnelIndex(list));
        if (!index.tiles.TryGetValue(RegionKey.Ocean(world),out var cells)) { return null; }
        Level.Tunnel? found = null;
        foreach (var entry in cells)
        {
            var tunnel = entry.Tunnel;
            if (required != null && tunnel != required || tunnel == found || !entry.Contains(world)) { continue; }
            // Multiple paths can share a cell at a junction.
            if (found == null || DistanceSquared(tunnel,world) < DistanceSquared(found,world)) { found = tunnel; }
        }
        return found;
    }

    private static float DistanceSquared(Level.Tunnel tunnel, Vector2 world)
    {
        float best = float.PositiveInfinity;
        for (int i = 1; i < tunnel.Nodes.Count; i++)
        {
            var p = MeshMath.Closest(tunnel.Nodes[i-1].ToVector2(),tunnel.Nodes[i].ToVector2(),world);
            best = Math.Min(best,Vector2.DistanceSquared(world,p));
        }
        return best;
    }
}