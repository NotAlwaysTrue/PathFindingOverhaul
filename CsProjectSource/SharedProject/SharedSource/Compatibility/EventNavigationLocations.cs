using System.Reflection;
using System.Reflection.Emit;
using Barotrauma;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static class EventNavigationLocations
{
    private static readonly AgentShape PointShape = AgentShape.Swimmer(0, 0);

    internal static IEnumerable<CodeInstruction> ReplaceWayPointList(IEnumerable<CodeInstruction> instructions,
        MethodInfo candidates, bool loadSecondArgument = false)
    {
        var list = AccessTools.Field(typeof(WayPoint), nameof(WayPoint.WayPointList));
        foreach (var op in instructions)
        {
            if (!op.LoadsField(list)) { yield return op; continue; }
            yield return new CodeInstruction(OpCodes.Ldarg_0).MoveLabelsFrom(op);
            if (loadSecondArgument) { yield return new CodeInstruction(OpCodes.Ldarg_1); }
            yield return new CodeInstruction(OpCodes.Call, candidates);
        }
    }

    // Keep real entities and links intact for campaign saves, docking and mission IDs.
    // Only these event queries substitute mesh locations for ordinary path points.
    private static List<WayPoint> EventMarkers() => WayPoint.WayPointList.FindAll(w =>
        (w.SpawnType & ~SpawnType.Disabled) != SpawnType.Path || w.Tags.Any());

    internal static bool ContainsBranch<T>(T main,IEnumerable<T> caves,Func<T,bool> contains) =>
        contains(main) || caves.Any(contains);

    internal static WayPoint? Terrain(Vector2 position, Level.Tunnel? tunnel = null)
    {
        var mesh = NavigationWorld.Instance.Get(RegionKey.Ocean(position), PointShape);
        var candidate = mesh.Project(position, RegionKey.TileSize / 2,
            (face,p) => NavigationWorld.Instance.Reachable(face,PointShape) && !ExteriorObstacles.Blocked(p,p,PointShape));
        if (candidate.Face == null) { return null; }
        var point = PathViews.Create(mesh, candidate.Point);
        if (tunnel != null && point.Tunnel != tunnel)
        {
            // Projection can move a blocked node outside its requested tunnel.
            if (Level.Loaded is not { Generating: false } level ||
                !ContainsBranch(level.Tunnels,level.Caves.Select(c => c.Tunnels),
                    list => TunnelIndex.Find(list,candidate.Point,tunnel) != null)) { return null; }
            point.Tunnel = tunnel;
        }
        return point;
    }

    internal static WayPoint? FromTunnel(Level.Tunnel tunnel, IEnumerable<Point> nodes)
    {
        foreach (var node in nodes)
        {
            if (Terrain(node.ToVector2(), tunnel) is WayPoint wp) { return wp; }
        }
        return null;
    }

    // Keep the game's spawn type, tag, module, player visibility and distance filters.
    [HarmonyPatch(typeof(SpawnAction), nameof(SpawnAction.GetSpawnPos),
        typeof(SpawnAction.SpawnLocationType), typeof(SpawnType?), typeof(IEnumerable<Identifier>),
        typeof(IEnumerable<Identifier>), typeof(bool), typeof(bool), typeof(bool), typeof(string), typeof(float))]
    private static class SpawnLocations
    {
        static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions) =>
            ReplaceWayPointList(instructions,
                AccessTools.Method(typeof(SpawnLocations), nameof(Candidates)), loadSecondArgument: true);

        private static List<WayPoint> Candidates(SpawnAction.SpawnLocationType location, SpawnType? type)
        {
            if (!NavigationSettings.Core || Level.Loaded is not { Generating: false } level) { return WayPoint.WayPointList; }
            var result = EventMarkers();
            if (type != SpawnType.Path && result.Any(w => SpawnAction.IsValidSubmarineType(location, w.Submarine) &&
                (!type.HasValue || w.SpawnType == type))) { return result; }
            foreach (var hull in Hull.HullList)
            {
                if (!SpawnAction.IsValidSubmarineType(location, hull.Submarine)) { continue; }
                if (location == SpawnAction.SpawnLocationType.OutsideOutpost)
                {
                    foreach (var gap in hull.ConnectedGaps)
                    {
                        if (gap.IsRoomToRoom || !NavigationWorld.Usable(gap, 0)) { continue; }
                        var p = Terrain(NavigationWorld.OutsidePoint(gap, hull, PointShape));
                        if (p == null) { continue; }
                        var world = p.WorldPosition;
                        p.Submarine = hull.Submarine;
                        p.rect.Location += (world - p.WorldPosition).ToPoint();
                        result.Add(p);
                    }
                    continue;
                }
                var shape = NavigationWorld.Instance.CrewShape;
                var mesh = NavigationWorld.Instance.Get(RegionKey.Room(hull), shape);
                foreach (var island in mesh.Islands)
                {
                    if (!NavigationWorld.Instance.Reachable(island.Faces[0],shape)) { continue; }
                    foreach (var face in island.Faces)
                    {
                        var point = mesh.ToWorld(face.Center);
                        if (mesh.Blocked(point,point,shape,face.Mode)) { continue; }
                        result.Add(PathViews.Create(mesh,point));
                        break;
                    }
                }
            }
            if (SpawnAction.IsValidSubmarineType(location, null))
            {
                foreach (var tunnel in level.Tunnels.Concat(level.Caves.SelectMany(c => c.Tunnels)).Distinct())
                {
                    if (FromTunnel(tunnel, tunnel.Nodes) is WayPoint point) { result.Add(point); }
                }
            }
            return result;
        }
    }

    [HarmonyPatch(typeof(MonsterEvent), "FindSpawnPosition")]
    private static class MonsterOffsets
    {
        static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions) =>
            ReplaceWayPointList(instructions,
                AccessTools.Method(typeof(MonsterOffsets), nameof(Candidates)));

        private static List<WayPoint> Candidates(MonsterEvent ev)
        {
            if (!NavigationSettings.Creatures || ev.SpawnPos is not Vector2 origin || Level.Loaded is not { Generating: false }) { return WayPoint.WayPointList; }
            var result = EventMarkers();
            foreach (var tunnel in Level.Loaded.Tunnels)
            {
                var nodes = tunnel.Nodes.Where(n => n.X > origin.X)
                    .OrderBy(n => Math.Abs(Vector2.DistanceSquared(n.ToVector2(), origin) - ev.offset * ev.offset));
                if (FromTunnel(tunnel, nodes) is WayPoint wp) { result.Add(wp); }
            }
            return result;
        }
    }

    [HarmonyPatch(typeof(DebugConsole), "TryFindTeleportPosition")]
    private static class CaveTeleport
    {
        static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
        {
            var getter = AccessTools.PropertyGetter(typeof(Level.Tunnel), nameof(Level.Tunnel.WayPoints));
            foreach (var op in instructions)
            {
                if (op.Calls(getter)) { op.opcode = OpCodes.Call; op.operand = AccessTools.Method(typeof(CaveTeleport), nameof(Locations)); }
                yield return op;
            }
        }

        private static List<WayPoint> Locations(Level.Tunnel tunnel)
        {
            if (!NavigationSettings.Core || tunnel.WayPoints.Count > 0 || tunnel.Nodes.Count == 0) { return tunnel.WayPoints; }
            int start = Rand.Range(0, tunnel.Nodes.Count, Rand.RandSync.Unsynced);
            var nodes = tunnel.Nodes.Skip(start).Concat(tunnel.Nodes.Take(start));
            return FromTunnel(tunnel, nodes) is WayPoint point ? [point] : [];
        }
    }
}
