using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// Swept SAT for translating, fixed-orientation convex fixtures. All positions
// are relative to the predicted obstacle, including its initial world offset.
internal static class ConvexSweep
{
    internal static bool Hit(Vector2[] moving, Vector2[] obstacle, Vector2 from, Vector2 to,
        float margin, out float time)
    {
        float enter = 0, leave = 1;
        bool Clip(Vector2[] sides)
        {
            Vector2 last = sides[^1];
            foreach (var p in sides)
            {
                Vector2 edge = p - last;
                last = p;
                if (edge.LengthSquared() < 1e-10f) { continue; }
                Vector2 axis = new(-edge.Y, edge.X);
                var a = Project(moving, axis, p);
                var b = Project(obstacle, axis, p);
                float pad = margin * axis.Length();
                float start = Vector2.Dot(from, axis);
                float low = b.Min - a.Max - pad - start;
                float high = b.Max - a.Min + pad - start;
                float delta = Vector2.Dot(to - from, axis);
                if (Math.Abs(delta) < 1e-7f)
                {
                    if (low > 0 || high < 0) { return false; }
                    continue;
                }
                if (delta < 0) { (low, high) = (high, low); }
                enter = Math.Max(enter, low / delta);
                leave = Math.Min(leave, high / delta);
                if (enter > leave) { return false; }
            }
            return true;
        }
        bool hit = Clip(moving) && Clip(obstacle);
        time = hit ? enter : float.PositiveInfinity;
        return hit;
    }

    private static (float Min, float Max) Project(Vector2[] vertices, Vector2 axis, Vector2 origin)
    {
        float min = float.PositiveInfinity, max = float.NegativeInfinity;
        foreach (var v in vertices)
        {
            float value = Vector2.Dot(v - origin, axis);
            min = Math.Min(min, value);
            max = Math.Max(max, value);
        }
        return (min, max);
    }
}