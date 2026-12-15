using Barotrauma;
using FarseerPhysics;
using FarseerPhysics.Collision;
using FarseerPhysics.Dynamics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// Point buckets for character snapshots. Large moving fixtures use Farseer's dynamic AABB tree.
internal sealed class SpatialHash
{
    private readonly Dictionary<(int, int), List<AvoidanceAgent>> buckets = [];
    private readonly Stack<List<AvoidanceAgent>> pool = [];
    internal readonly Dictionary<Character, AvoidanceAgent> Agents = [];
    internal float Reach;
    internal Category CharacterCategories;
    private readonly Dictionary<(int, int, int), List<Fixture>> cells = [];
    private readonly Stack<List<Fixture>> fixturePool = [];
    private readonly Func<Fixture, bool> collect;
    private List<Fixture> current = null!;
    internal SpatialHash() => collect = Collect;
    private bool Collect(Fixture f)
    {
        if (!f.IsSensor && f.Body.Enabled && f.Body.UserData is not (Character or Limb)) { current.Add(f); }
        return true;
    }

    // One broadphase traversal per occupied physics cell and reach class.
    internal List<Fixture> Fixtures(Vector2 position, float radius)
    {
        const float size = 2048;
        int x = (int)MathF.Floor(position.X / size), y = (int)MathF.Floor(position.Y / size);
        int pad = (int)MathF.Ceiling(radius / size);
        if (cells.TryGetValue((x, y, pad), out var result)) { return result; }
        current = fixturePool.TryPop(out var list) ? list : [];
        var lo = ConvertUnits.ToSimUnits(new Vector2(x - pad, y - pad) * size);
        var hi = ConvertUnits.ToSimUnits(new Vector2(x + 1 + pad, y + 1 + pad) * size);
        var box = new AABB(lo, hi);
        GameMain.World.QueryAABB(collect, ref box);
        cells[(x, y, pad)] = current;
        return current;
    }
    private static int Cell(float value) => (int)MathF.Floor(value / 800);
    internal void Clear()
    {
        foreach (var list in buckets.Values) { list.Clear(); pool.Push(list); }
        foreach (var list in cells.Values) { list.Clear(); fixturePool.Push(list); }
        cells.Clear();
        buckets.Clear(); Agents.Clear(); Reach = 0; CharacterCategories = 0;
    }
    internal void Capture()
    {
        Clear();
        foreach (var c in Character.CharacterList)
        {
            if (c.Removed || !c.Enabled || c.AnimController?.Collider?.FarseerBody is not { Enabled: true } body) { continue; }
            var a = AvoidanceAgent.Capture(c, body);
            Agents.Add(c, a);
            foreach (var f in body.FixtureList) { CharacterCategories |= f.CollisionCategories; }
            var key = (Cell(a.Position.X), Cell(a.Position.Y));
            if (!buckets.TryGetValue(key, out var bucket)) { buckets[key] = bucket = pool.TryPop(out var list) ? list : []; }
            bucket.Add(a);
            Reach = Math.Max(Reach, a.Radius + a.Velocity.Length() * 1.2f);
        }
    }
    internal void Nearby(Vector2 p, float range, List<AvoidanceAgent> result)
    {
        result.Clear();
        range += Reach;
        if (range > 4000) { result.AddRange(Agents.Values); return; }
        for (int i = Cell(p.X - range); i <= Cell(p.X + range); i++)
            for (int j = Cell(p.Y - range); j <= Cell(p.Y + range); j++)
            {
                if (buckets.TryGetValue((i, j), out var list)) { result.AddRange(list); }
            }
    }
}