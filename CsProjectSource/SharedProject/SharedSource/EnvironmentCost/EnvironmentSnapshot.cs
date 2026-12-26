using System.Runtime.CompilerServices;
using Barotrauma;

namespace PathFindingOverhaul;

internal readonly record struct EnvironmentCost(float Flooding, float Combat, float Fire, float Pressure)
{
    internal float Total => Flooding + Combat + Fire + Pressure;
    public static EnvironmentCost operator +(EnvironmentCost a, EnvironmentCost b) =>
        new(a.Flooding + b.Flooding, a.Combat + b.Combat, a.Fire + b.Fire, a.Pressure + b.Pressure);
}

internal struct RouteCost
{
    internal float Travel, Interaction, Unsafe;
    internal EnvironmentCost Environment;
    internal readonly float Total => Travel + Interaction + Environment.Total;
    internal readonly string Describe() =>
        $"Travel {Travel:F2}  Interaction {Interaction:F2}  Total {Total:F2}\n" +
        $"Flood {Environment.Flooding:F2}  Combat {Environment.Combat:F2}  Fire {Environment.Fire:F2}  Pressure {Environment.Pressure:F2}";
}

// Coordinates relative to the hull center stay valid while the submarine moves.
internal sealed class EnvironmentSnapshot
{
    internal readonly List<FireCost> Fires = [];
    internal double Next;
    internal int Version, Count;
    internal float Water, Surface, Pressure;
    internal void Refresh(Hull hull)
    {
        float water = Math.Clamp(hull.WaterPercentage / 100f, 0, 1);
        float pressure = Math.Clamp(hull.LethalPressure / 100f, 0, 1);
        if (Version != 0 && Timing.TotalTime < Next && Count == hull.FireCount &&
            Math.Abs(pressure - Pressure) < 0.1f && (pressure > 0) == (Pressure > 0) &&
            Math.Abs(water - Water) < 0.1f && (water > 0) == (Water > 0)) { return; }
        using var sample = new NavigationMetrics.Sample(NavigationMetrics.Snapshots);
        Next = Timing.TotalTime + 0.2;
        float surface = hull.WorldSurface - hull.WorldPosition.Y;
        bool changed = Version == 0 || Math.Abs(Water - water) > 0.002f || Math.Abs(surface - Surface) > 1 ||
            (water > 0) != (Water > 0) || (pressure > 0) != (Pressure > 0) || Math.Abs(pressure - Pressure) > 0.005f;
        Count = hull.FireCount;
        int index = 0;
        foreach (var fire in hull.FireSources)
        {
            if (!fire.DamagesCharacters) { continue; }
            var next = FireCost.From(fire, hull);
            if (index == Fires.Count) { Fires.Add(next); changed = true; }
            else if (Fires[index] != next) { Fires[index] = next; changed = true; }
            index++;
        }
        if (index < Fires.Count) { Fires.RemoveRange(index, Fires.Count - index); changed = true; }
        if (changed) { Water = water; Surface = surface; Pressure = pressure; Version++; }
    }
}

internal static class EnvironmentCostWorld
{
    private static readonly ConditionalWeakTable<Hull, EnvironmentSnapshot> rooms = new();
    internal static EnvironmentSnapshot Get(Hull h)
    {
        var snapshot = rooms.GetOrCreateValue(h);
        snapshot.Refresh(h);
        return snapshot;
    }
    internal static EnvironmentSnapshot Read(Hull h)
    {
        if (rooms.TryGetValue(h, out var snapshot)) { return snapshot; }
        snapshot = new();
        snapshot.Refresh(h);
        return snapshot;
    }
    internal static void Clear() { rooms.Clear(); CombatCost.Clear(); }
}
