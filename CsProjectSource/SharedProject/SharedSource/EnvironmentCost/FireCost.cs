using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal readonly record struct FireCost(float Left, float Right, float Bottom, float Top, float Range)
{
    internal static FireCost From(FireSource fire, Hull room)
    {
        var p = fire.WorldPosition - room.WorldPosition;
        return new(p.X, p.X + fire.Size.X, p.Y - fire.Size.Y, Math.Max(room.Rect.Height / 2f, p.Y + fire.FlameHeight), fire.DamageRange);
    }

    internal float Risk(Vector2 p)
    {
        if (p.Y < Bottom || p.Y > Top) { return 0; }
        float dx = Math.Max(Left - p.X, p.X - Right);
        if (dx <= 0) { return 1; }
        if (dx <= Range) { return 0.8f; }
        return 0.8f * Math.Clamp(1 - (dx - Range) / 50, 0, 1);
    }
}