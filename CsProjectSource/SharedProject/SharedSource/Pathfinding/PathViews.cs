using System.Runtime.CompilerServices;
using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static class PathViews
{
    private sealed class SurfacePoint : WayPoint
    {
        private SurfacePoint() : base(Rectangle.Empty,null) { }
        internal MovingSurface Surface = null!;
        internal Vector2 Local;
        public override Vector2 Position => Surface.ToWorld(Local);
    }

    internal static RegionKey RegionOf(WayPoint point) => point is SurfacePoint moving ? new(null,0,0,Surface:moving.Surface) :
        point.CurrentHull is Hull hull ? RegionKey.Room(hull) :
        point.Submarine is Submarine sub && !ExteriorObstacles.IsFixedScene(sub) ? RegionKey.Shell(sub) : RegionKey.Ocean(point.WorldPosition);

    // WayPoint's normal constructors register a network entity, insert it in two global lists
    // and (in the editor) may record an undo operation. A route view has none of those lifetimes.
    internal static WayPoint Location(Vector2 world, Submarine? sub, Hull? hull,MovingSurface? surface = null)
    {
        var wp = (WayPoint)RuntimeHelpers.GetUninitializedObject(surface == null ? typeof(WayPoint) : typeof(SurfacePoint));
        if (wp is SurfacePoint moving) { moving.Surface = surface!; moving.Local = surface!.ToLocal(world); }
        wp.Submarine = sub;
        wp.ShouldBeSaved = false;
        Vector2 pos = world - (sub?.Position ?? Vector2.Zero);
        wp.rect = new Rectangle((int)Math.Round(pos.X) - 2, (int)Math.Round(pos.Y) + 2, 4, 4);
        wp.CurrentHull = hull;
        wp.idCardTags = [];
        wp.tags = [];
        Unsafe.AsRef(in wp.linkedTo) = [];
        Unsafe.AsRef(in wp.BlockingItems) = [];
        Unsafe.AsRef(in wp.ObstructedConnections) = [];
        Unsafe.AsRef(in wp.Prefab) = CoreEntityPrefab.WayPointPrefab;
        return wp;
    }

    internal static WayPoint Create(Region region, Vector2 world, Gap? gap = null)
    {
        Hull? hull = region.Key.Hull;
        var wp = Location(world,region.Key.Frame,hull,region.Key.Surface);
        wp.ConnectedGap = gap;
        wp.Ladders = region.LadderAt(world - region.Offset);
        wp.Stairs = region.StairsAt(world - region.Offset);
        if (Level.Loaded is not { } level) { return wp; }
        if (wp.Submarine != null && level.Ruins != null)
        {
            foreach (var ruin in level.Ruins)
            {
                if (ruin.Submarine == wp.Submarine) { wp.Ruin = ruin; break; }
            }
        }
        if (hull == null)
        {
            if (level.Caves != null)
            {
                foreach (var cave in level.Caves)
                {
                    if (cave.Area.Contains(world)) { wp.Cave = cave; break; }
                }
            }
            if (!level.Generating) { wp.Tunnel = TunnelIndex.Find(wp.Cave?.Tunnels ?? level.Tunnels,world); }
        }
        return wp;
    }
}

internal readonly record struct RoutePoint(Region Region, Vector2 World, Gap? Gap = null);
