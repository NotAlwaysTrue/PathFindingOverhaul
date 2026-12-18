using Barotrauma;

namespace PathFindingOverhaul;

internal static class PressureCost
{
    internal static float Risk(float pressure, float worldY, float protection)
    {
        if (pressure <= 0 || protection == float.MaxValue) { return 0; }
        float depth = Math.Max(1, Level.Loaded?.GetRealWorldDepth(worldY) ?? 1);
        return AtDepth(pressure,depth,protection);
    }

    internal static float AtDepth(float pressure,float depth,float protection) => pressure * Math.Clamp(1 - protection / depth, 0, 1);
}