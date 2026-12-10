using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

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
        if (Level.Loaded is Level level)
        {
            wp.Ruin = level.Ruins?.Find(r => r.Submarine == wp.Submarine && wp.Submarine != null);
            if (hull == null)
            {
                wp.Cave = level.Caves?.Find(c => c.Area.Contains(world));
                wp.Tunnel = region.TunnelAt(level, world, wp.Cave);
            }
        }
        return wp;
    }
}

internal readonly record struct RoutePoint(Region Region, Vector2 World, Gap? Gap = null);

internal sealed class QueryPolicy(PathFinder finder, Submarine? frame, float width, float outside,
    Func<PathNode, bool>? start, Func<PathNode, bool>? end, Func<PathNode, bool>? filter)
{
    private readonly Dictionary<RoutePoint, PathNode> views = new();
    private static readonly System.Reflection.MethodInfo HelmPenalty = AccessTools.DeclaredMethod(typeof(Steering),"GetNodePenalty");
    private readonly bool vanillaHelm = finder.GetNodePenalty?.Method == HelmPenalty &&
        finder.GetNodePenalty.GetInvocationList().Length == 1 && Harmony.GetPatchInfo(HelmPenalty)?.Owners.Any() != true;
    internal bool DistanceOnly => vanillaHelm && filter == null && finder.GetSingleNodePenalty == null;
    internal bool HasCallbacks => filter != null || finder.GetNodePenalty != null || finder.GetSingleNodePenalty != null;
    internal float GapWidth => width;
    internal string? BlockedReason { get; private set; }
    private PathNode View(RoutePoint key)
    {
        if (views.TryGetValue(key, out var node)) { return node; }
        var view = PathViews.Create(key.Region, key.World, key.Gap);
        views[key] = node = new(view) { TempPosition = ConvertUnits.ToSimUnits(key.World - (frame?.Position ?? Vector2.Zero)) };
        return node;
    }

    internal bool Endpoint(Face f, Vector2 p, bool first)
    {
        var point = new RoutePoint(f.Region, p);
        var endpointFilter = first ? start : end;
        return (endpointFilter == null || endpointFilter(View(point))) && Allowed(point);
    }

    private bool Allowed(RoutePoint n) => (filter == null || filter(View(n))) &&
        (finder.GetSingleNodePenalty == null || finder.GetSingleNodePenalty(View(n)).HasValue);

    internal float Step(RoutePoint a, RoutePoint b, RoutePoint? passageApproach = null)
    {
        float exposure = ConvertUnits.ToSimUnits(Vector2.Distance(a.World,b.World));
        if (DistanceOnly) { return exposure; }
        Vector2? approach = null;
        if (b.Gap?.ConnectedDoor is Door door)
        {
            RoutePoint source = passageApproach ?? a;
            Vector2 offset = source.World - door.Item.WorldPosition;
            if (Math.Abs(door.IsHorizontal ? offset.Y : offset.X) < 2)
            {
                approach = source.Region.Key.Hull?.WorldPosition ?? 2 * door.Item.WorldPosition - b.World;
            }
            else { approach = source.World; }
        }
        using var doorApproach = new DoorApproachPenalty.Scope(approach);
        var single = finder.GetSingleNodePenalty;
        float? singleCost = single == null ? 0f : single(View(b));
        if (singleCost == null || filter != null && !filter(View(b)))
        {
            BlockedReason = b.Gap?.ConnectedDoor is Door blockedDoor ? $"Door {blockedDoor.Item.ID} rejected by access or node filter" : "Node filter or single-node callback rejected passage";
            return float.PositiveInfinity;
        }
        float? penalty = !vanillaHelm && finder.GetNodePenalty != null ? finder.GetNodePenalty(View(a),View(b)) : singleCost;
        if (!penalty.HasValue || !float.IsFinite(penalty.Value))
        { BlockedReason = "Movement or edge callback rejected passage"; return float.PositiveInfinity; }
        float cost = exposure + Math.Max(0, penalty.Value);
        if (finder.GetSingleNodePenalty?.Target is IndoorsSteeringManager steering &&
            steering.character?.AIController is HumanAIController human && b.Region.Key.Hull is Hull room)
        {
            if (human.UnsafeHulls.Contains(room)) { cost += exposure * 4; }
            if (room.FireCount > 0) { cost += exposure * room.FireCount; }
        }
        if (a.Region.Key.Hull == null) { cost += Math.Max(0, outside) + (finder.ApplyPenaltyToOutsideNodes ? 100 : 0); }
        return cost;
    }
}
