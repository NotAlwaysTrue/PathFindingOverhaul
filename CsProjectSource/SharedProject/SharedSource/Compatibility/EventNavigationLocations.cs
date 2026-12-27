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

    // Keep the saved graph intact. Tags alone do not turn a path node into a spawn point.
    private static List<WayPoint> EventMarkers() => WayPoint.WayPointList.FindAll(static w =>
        w.SpawnType != SpawnType.Path && !w.SpawnType.HasFlag(SpawnType.Disabled));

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
            if (!NavigationSettings.Core) { return WayPoint.WayPointList; }
            var result = EventMarkers();
            if (Level.Loaded is not { Generating: false } level) { return result; }
            if (location == SpawnAction.SpawnLocationType.OutsideOutpost)
            {
                // Interior spawn markers also belong to the station. They cannot satisfy
                // OutsideOutpost, even when the script leaves the spawn type unspecified.
                foreach (var station in Submarine.Loaded)
                {
                    if (station.Info.IsOutpost) { AddExteriorLocations(level, station, result); }
                }
                return result;
            }
            if (type != SpawnType.Path && result.Any(w => SpawnAction.IsValidSubmarineType(location, w.Submarine) &&
                (!type.HasValue || w.SpawnType == type))) { return result; }
            foreach (var hull in Hull.HullList)
            {
                if (!SpawnAction.IsValidSubmarineType(location, hull.Submarine)) { continue; }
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

        // Start reachability in the sea, independent of the crew's access to the airlock.
        private static readonly AgentShape ExteriorShape = PointShape with { Walk = false, Climb = false };

        private static void AddExteriorLocations(Level level, Submarine station, List<WayPoint> result)
        {
            // Match the game's outpost clearance, including the docked boat. Sample at
            // most one face per tile so detailed geometry does not bias random spawns.
            var bounds = station.GetDockedBorders();
            var low = station.WorldPosition + new Vector2(bounds.Left - 3500, bounds.Y - bounds.Height - 2000);
            var high = station.WorldPosition + new Vector2(bounds.Right + 3500, bounds.Y + 2000);
            var first = RegionKey.Ocean(Vector2.Max(low, Vector2.Zero));
            var last = RegionKey.Ocean(Vector2.Min(high, level.Size.ToVector2()));
            var world = NavigationWorld.Instance;
            for (int x = first.X; x <= last.X; x++)
            for (int y = first.Y; y <= last.Y; y++)
            {
                var region = world.Geometry(new(null, x, y), ExteriorShape);
                foreach (var face in world.AvailableFaces(region, ExteriorShape))
                {
                    // SpawnAction requires an outpost owner even for a point in open water.
                    var point = PathViews.Location(region.ToWorld(face.Center), station, null);
                    var p = point.WorldPosition;
                    if (p.X < low.X || p.X > high.X || p.Y < low.Y || p.Y > high.Y ||
                        !level.IsPositionWithinBounds(p) || level.IsPositionInsideWall(p) ||
                        Hull.FindHull(p, useWorldCoordinates: true) != null) { continue; }
                    result.Add(point);
                    break;
                }
            }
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
            if (!NavigationSettings.Core) { return WayPoint.WayPointList; }
            var result = EventMarkers();
            if (ev.SpawnPos is not Vector2 origin || Level.Loaded is not { Generating: false }) { return result; }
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
    private static class TeleportLocations
    {
        static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
        {
            var getter = AccessTools.PropertyGetter(typeof(Level.Tunnel), nameof(Level.Tunnel.WayPoints));
            var getWaypoints = AccessTools.Method(typeof(Submarine), nameof(Submarine.GetWaypoints), [typeof(bool)]);
            foreach (var op in instructions)
            {
                if (op.Calls(getter)) { op.opcode = OpCodes.Call; op.operand = AccessTools.Method(typeof(TeleportLocations), nameof(Cave)); }
                else if (op.Calls(getWaypoints)) { op.opcode = OpCodes.Call; op.operand = AccessTools.Method(typeof(TeleportLocations), nameof(Vessel)); }
                yield return op;
            }
        }

        private static List<WayPoint> Vessel(Submarine sub, bool connected)
        {
            if (!NavigationSettings.Core) { return sub.GetWaypoints(connected); }
            var result = sub.GetEntities(connected, EventMarkers());
            if (!result.Exists(static w => w.SpawnType == SpawnType.Human) &&
                RandomPathLocation.Pick(sub, false, Rand.RandSync.Unsynced) is WayPoint point)
            {
                result.Add(point);
            }
            return result;
        }

        private static List<WayPoint> Cave(Level.Tunnel tunnel)
        {
            if (!NavigationSettings.Core) { return tunnel.WayPoints; }
            if (tunnel.Nodes.Count == 0) { return []; }
            int start = Rand.Range(0, tunnel.Nodes.Count, Rand.RandSync.Unsynced);
            var nodes = tunnel.Nodes.Skip(start).Concat(tunnel.Nodes.Take(start));
            return FromTunnel(tunnel, nodes) is WayPoint point ? [point] : [];
        }
    }
}
