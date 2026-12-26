using Barotrauma;
using Clipper2Lib;
using FarseerPhysics;
using FarseerPhysics.Collision.Shapes;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// Coordinates are relative to the rigid body. Its transform is the only part
// that changes after the round's clearance meshes have been prepared.
internal sealed partial class MovingSurface
{
    internal readonly Body Body;
    private readonly Vector2[][] polygons;
    private readonly Vector2 min, max;
    internal bool Active => Body.World != null && Body.Enabled;
    internal Vector2 Position => ConvertUnits.ToDisplayUnits(Body.Position);
    internal Vector2 Center => ToWorld((min+max)*0.5f);
    private readonly float radius;
    internal (RegionKey Min, RegionKey Max) TileRange
    {
        get
        {
            var center = Center;
            var extent = new Vector2(radius);
            return (RegionKey.Ocean(center - extent), RegionKey.Ocean(center + extent));
        }
    }
    internal bool Overlaps(Vector2 lo,Vector2 hi)
    {
        var p = Center;
        return Active && p.X+radius >= lo.X && p.X-radius <= hi.X && p.Y+radius >= lo.Y && p.Y-radius <= hi.Y;
    }
    internal Vector2 ToWorld(Vector2 p) => ConvertUnits.ToDisplayUnits(Body.GetWorldPoint(ConvertUnits.ToSimUnits(p)));
    internal Vector2 ToLocal(Vector2 p) => ConvertUnits.ToDisplayUnits(Body.GetLocalPoint(ConvertUnits.ToSimUnits(p)));

    internal MovingSurface(Body body)
    {
        Body = body;
        polygons = body.FixtureList.Where(IsSolid).Select(f => f.Shape is CircleShape c
            ? CircleVertices(c) : ((PolygonShape)f.Shape).Vertices.Select(ConvertUnits.ToDisplayUnits).ToArray()).ToArray();
        min = new(float.PositiveInfinity);
        max = new(float.NegativeInfinity);
        foreach (var polygon in polygons)
            foreach (var vertex in polygon)
            { min = Vector2.Min(min,vertex); max = Vector2.Max(max,vertex); }
        radius = Vector2.Distance(min,max)*0.5f;
    }

    internal static bool IsSolid(Fixture f) => !f.IsSensor && f.Shape is PolygonShape or CircleShape &&
        (f.Body.UserData is not LevelObject || (f.CollidesWith & Physics.CollisionCharacter) != 0);

    private static readonly Vector2[] unitCircle = Enumerable.Range(0,16).Select(i =>
        new Vector2(MathF.Cos(i * MathF.Tau / 16),MathF.Sin(i * MathF.Tau / 16)) / MathF.Cos(MathF.PI / 16)).ToArray();

    private static Vector2[] CircleVertices(CircleShape c)
    {
        var center = ConvertUnits.ToDisplayUnits(c.Position);
        float radius = ConvertUnits.ToDisplayUnits(c.Radius);
        return unitCircle.Select(v => center + radius*v).ToArray();
    }

    internal static void CircleVertices(Body body, CircleShape circle, Span<Vector2> vertices)
    {
        var center = ConvertUnits.ToDisplayUnits(body.GetWorldPoint(circle.Position));
        float radius = ConvertUnits.ToDisplayUnits(circle.Radius);
        for (int i=0; i<unitCircle.Length; i++) { vertices[i] = center + radius*unitCircle[i]; }
    }

    internal bool Near(Vector2 point, float margin)
    {
        Vector2 p = ToLocal(point);
        return p.X >= min.X-margin && p.X <= max.X+margin && p.Y >= min.Y-margin && p.Y <= max.Y+margin;
    }

    internal Paths64 Shell(AgentShape agent, Region region)
    {
        if (polygons.Length == 0) { return []; }
        float radius = Math.Max(agent.Low.Length(),agent.High.Length());
        float margin = ExteriorObstacles.ShellMargin + radius;
        Vector2 lo = agent.Low, hi = agent.High;
        if (!Body.FixedRotation || Body.Rotation != 0)
        { lo = new(-radius); hi = new(radius); }
        var solids = new Paths64(polygons.Select(p => MeshMath.Expand(p,lo,hi)));
        if (agent.Character) { foreach (var contour in solids) { region.AddObstacle(contour); } }
        return Clipper.Difference(new Paths64 { MeshMath.Box(min.X-margin,min.Y-margin,max.X+margin,max.Y+margin) },
            solids,FillRule.NonZero);
    }
}

internal sealed partial class NavigationWorld
{
    private readonly Dictionary<Body,MovingSurface> movingSurfaces = new();
    private readonly List<MovingSurface> mobileTerrain = new();
    private readonly FixedIceIndex fixedIce = new();
    private readonly Dictionary<object,List<(RegionKey Key,AgentShape Shape)>> ownedMeshes = new();
    private World? observedWorld;
    internal IEnumerable<MovingSurface> MovingSurfaces => mobileTerrain;
    internal bool IsMovingSurface(Body body) => movingSurfaces.ContainsKey(body);
    internal bool MovingObstacleNear(Vector2 lo,Vector2 hi)
    {
        foreach (var surface in mobileTerrain)
        { if (surface.Overlaps(lo,hi)) { return true; } }
        return fixedIce.Overlaps(lo, hi);
    }

    private sealed class FixedIceIndex
    {
        private readonly Dictionary<(int X, int Y), List<MovingSurface>> tiles = new();

        internal void Clear() => tiles.Clear();
        internal void Add(MovingSurface surface) => Update(surface, add: true);
        internal void Remove(MovingSurface surface) => Update(surface, add: false);

        private void Update(MovingSurface surface, bool add)
        {
            var (min, max) = surface.TileRange;
            for (int x = min.X; x <= max.X; x++)
            for (int y = min.Y; y <= max.Y; y++)
            {
                if (!tiles.TryGetValue((x, y), out var list))
                {
                    if (!add) { continue; }
                    tiles[(x, y)] = list = [];
                }
                if (add) { list.Add(surface); }
                else if (list.Remove(surface) && list.Count == 0) { tiles.Remove((x, y)); }
            }
        }

        internal bool Overlaps(Vector2 lo, Vector2 hi)
        {
            if (tiles.Count == 0) { return false; }
            var min = RegionKey.Ocean(lo);
            var max = RegionKey.Ocean(hi);
            for (int x = min.X; x <= max.X; x++)
            for (int y = min.Y; y <= max.Y; y++)
            {
                if (!tiles.TryGetValue((x, y), out var candidates)) { continue; }
                foreach (var surface in candidates)
                {
                    if (surface.Overlaps(lo, hi)) { return true; }
                }
            }
            return false;
        }
    }

    private void PrepareMovingSurfaces(Level loaded)
    {
        observedWorld = GameMain.World;
        observedWorld.BodyRemoved += OnBodyRemoved;
        HashSet<Body> wallBodies = [], iceBodies = [];
        foreach (var wall in loaded.ExtraWalls)
        {
            if (wall.Body is not { } body) { continue; }
            wallBodies.Add(body);
            if (wall is DestructibleLevelWall { Destroyed: false }) { iceBodies.Add(body); }
        }
        foreach (var body in observedWorld.BodyList)
        {
            if (body.BodyType == BodyType.Static && !iceBodies.Contains(body) &&
                    body.UserData is not LevelObject { Prefab.TakeLevelWallDamage:true } ||
                !(wallBodies.Contains(body) || body.UserData is LevelObject) ||
                !body.FixtureList.Any(MovingSurface.IsSolid)) { continue; }
            var surface = new MovingSurface(body);
            movingSurfaces.Add(body,surface);
            if (body.BodyType != BodyType.Static) { mobileTerrain.Add(surface); continue; }
            fixedIce.Add(surface);
        }
    }

    private void OnBodyRemoved(World sender,Body body)
    {
        if (!movingSurfaces.Remove(body,out var surface)) { return; }
        if (!mobileTerrain.Remove(surface)) { fixedIce.Remove(surface); }
        RemoveOwnedMeshes(surface);
    }

    internal void RemoveSubmarine(Submarine sub)
    {
        RemoveOwnedMeshes(sub);
        hiddenInteriorDoors.RemoveAll(entry => entry.Door.Item.Submarine == sub);
        breachedWalls.RemoveWhere(w => w.Submarine == sub);
        breachIndexes.Clear();
        foreach (var hull in dockingPassages.Keys.Where(h => h.Submarine == sub).ToArray()) { RemoveDockingPassage(hull); }
        ExteriorObstacles.Remove(sub);
        stairs.Remove(sub);
        adjacentRooms.Clear();
        partitions.Clear();
        foreach (var port in dockingAnchors.Keys.Where(p => p.Item.Submarine == sub).ToArray()) { dockingAnchors.Remove(port); }
        foreach (var hull in dockingRooms.Keys.Where(h => h.Submarine == sub).ToArray()) { dockingRooms.Remove(hull); }
        InvalidateOutsideGaps();
    }

    private void RemoveOwnedMeshes(object owner)
    {
        QueryRevision++;
        if (!ownedMeshes.Remove(owner,out var keys)) { return; }
        foreach (var id in keys)
        {
            if (!regions.Remove(id,out var entry)) { continue; }
            var region = entry.Mesh;
            // Owner removal is the sole in-round exception to the frozen mesh.
            region.Obsolete = true;
            if (region.Key.Hull is Hull hull)
            {
                bakedPassages.Remove(hull);
                foreach (var face in region.RawFaces) { swimAnchors.Remove(face); }
            }
            foreach (var index in shellIndexes.Values)
            {
                if (!index.Shells.Remove(region,out var contacts)) { continue; }
                index.Offsets.Remove(region);
                foreach (var c in contacts)
                {
                    if (index.Tiles.TryGetValue(c.Tile,out var list))
                    { list.Remove(c); if (list.Count == 0) { index.Tiles.Remove(c.Tile); } }
                }
            }
            foreach (var map in bakedReach.Values)
                foreach (var island in region.Islands) { map.Known.Remove(island); }
        }
#if CLIENT
        foreach (var map in bakedReach.Values)
        {
            map.Seeds.RemoveAll(static seed => seed.Face.Region.Obsolete);
        }
#endif
    }
}
