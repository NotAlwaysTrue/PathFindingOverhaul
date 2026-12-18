using Barotrauma;
using System.Runtime.CompilerServices;
namespace PathFindingOverhaul;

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