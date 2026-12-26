using Barotrauma;

namespace PathFindingOverhaul;

internal static class FloodingCost
{
    // Split at the center line. The small wading cost is independent of respiration.
    internal static float Fraction(float a, float b, float surface)
    {
        if (a >= surface && b >= surface) { return 0; }
        if (a <= surface && b <= surface) { return 1; }
        return (surface - Math.Min(a, b)) / Math.Abs(b - a);
    }

    internal static float TravelTime(float distance, float wetFraction, float drySpeed, float swimSpeed) =>
        distance * ((1 - wetFraction) / drySpeed + wetFraction / swimSpeed);

    internal static float Risk(float depth, float height, float air)
    {
        float immersed = Math.Clamp((depth / height + 1) * 0.5f, 0, 1);
        float wading = 0.08f * Math.Min(immersed, 1 - immersed) * 2;
        return Math.Max(wading, air * Math.Clamp(depth / height, 0, 1));
    }
}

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
