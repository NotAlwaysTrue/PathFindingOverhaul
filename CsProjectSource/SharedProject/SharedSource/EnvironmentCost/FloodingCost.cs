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

    internal static float Risk(float depth, float height, float air)
    {
        float immersed = Math.Clamp((depth / height + 1) * 0.5f, 0, 1);
        float wading = 0.08f * Math.Min(immersed, 1 - immersed) * 2;
        return Math.Max(wading, air * Math.Clamp(depth / height, 0, 1));
    }
}