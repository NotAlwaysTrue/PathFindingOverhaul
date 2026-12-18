using Barotrauma;
using Microsoft.Xna.Framework;
using System.Runtime.InteropServices;

namespace PathFindingOverhaul;

internal sealed class EnvironmentEvaluator(HumanAIController ai, bool observe = true)
{
    private EnvironmentProfile? profile;
    internal EnvironmentProfile Profile => profile ??= EnvironmentProfile.For(ai);
    internal float? SampledBurn { get; private set; }
    internal float BurnMultiplier => SampledBurn ??= FireCost.BurnMultiplier(ai.Character);
    internal readonly CombatCost Combat = observe ? CombatCost.For(ai) : CombatCost.Peek(ai);
    private List<float>? cutBuffer;
    private Hull? cachedRoom;
    private bool hasContacts;
    private EnvironmentSnapshot cached = null!;
    internal bool SawHazard { get; private set; }

    private EnvironmentSnapshot Room(Hull room)
    {
        if (room != cachedRoom)
        {
            cachedRoom = room;
            cached = observe ? EnvironmentCostWorld.Get(room) : EnvironmentCostWorld.Read(room);
            hasContacts = false;
            foreach (var contact in Combat.Known)
            {
                if (contact.Room == room) { hasContacts = true; break; }
            }
            if (cached.Water > 0 || cached.Pressure > 0 || cached.Fires.Count > 0) { SawHazard = true; }
        }
        return cached;
    }

    internal EnvironmentCost At(Hull room, EnvironmentSnapshot s, Vector2 p)
    {
        float fire = 0, combat = 0;
        foreach (var f in s.Fires) { fire = Math.Max(fire, f.Risk(p)); }
        foreach (var contact in Combat.Known)
        {
            if (contact.Room != room) { continue; }
            float risk = Math.Max(0, 1 - Vector2.Distance(p, contact.Local) / CombatCost.Range) * contact.Strength;
            combat = Math.Max(combat, risk * (contact.Enemy != null && Profile.Enemy == contact.Enemy ? 1 : EnvironmentProfile.CombatWeight));
        }
        float wet = s.Water > 0 ? FloodingCost.Risk(s.Surface - p.Y, Profile.HalfHeight, Profile.Air) : 0;
        float pressure = PressureCost.Risk(s.Pressure, p.Y + room.WorldPosition.Y, Profile.Protection);
        if (fire > 0) { fire *= BurnMultiplier * (Profile.Extinguish == room ? 2 : EnvironmentProfile.FireWeight); }
        return new(wet * EnvironmentProfile.FloodWeight, combat, fire, pressure * EnvironmentProfile.PressureWeight);
    }

    // Split at exposure boundaries before integrating. Small fires must not disappear on long edges.
    internal static bool Unsafe(bool known, float oxygen, float air, bool item) =>
        known && (oxygen < 30 && air > 0 || item);

    internal bool Unsafe(Hull h) => ai.UnsafeHulls.Contains(h) &&
        Unsafe(true,h.OxygenPercentage,Profile.Air,HasDangerousItem(h));

    internal void Integrate(Hull h, Vector2 from, Vector2 to, float distance, float drySpeed, float swimSpeed, ref RouteCost cost)
    {
        var s = Room(h);
        // Preserve unrelated native unsafe-room reasons (e.g. low air and hazardous items).
        if (Unsafe(h))
        {
            float penalty = 4 * distance / drySpeed;
            cost.Interaction += penalty;
            cost.Unsafe += penalty;
        }
        if (s.Water <= 0 && s.Pressure <= 0 && s.Fires.Count == 0 && !hasContacts)
        { cost.Travel += distance / drySpeed; return; }
        using var timer = new NavigationMetrics.Sample(NavigationMetrics.Evaluation);
        Vector2 a = from - h.WorldPosition, b = to - h.WorldPosition, d = b - a;
        float wet = s.Water > 0 ? FloodingCost.Fraction(a.Y, b.Y, s.Surface) : 0;
        cost.Travel += distance * ((1 - wet) / drySpeed + wet / swimSpeed);
        // Outside the wading band, flood risk is constant. With no other
        // exposure boundaries the whole segment is one integration interval.
        if (s.Fires.Count == 0 && !hasContacts && (d.Y == 0 ||
            s.Pressure <= 0 && (Math.Max(a.Y,b.Y) <= s.Surface - Profile.HalfHeight ||
                                Math.Min(a.Y,b.Y) >= s.Surface + Profile.HalfHeight)))
        {
            float dt = distance / (wet > 0 ? swimSpeed : drySpeed);
            var risk = At(h, s, a + d * 0.5f);
            cost.Environment += new EnvironmentCost(risk.Flooding * dt, 0, 0, risk.Pressure * dt);
            return;
        }
        var cuts = cutBuffer ??= new(16);
        cuts.Clear(); cuts.Add(0); cuts.Add(1);
        void Cut(float t) { if (t > 0 && t < 1) { cuts.Add(t); } }
        void X(float x) => Cut((x - a.X) / d.X);
        void Y(float y) => Cut((y - a.Y) / d.Y);
        if (s.Water > 0) { Y(s.Surface); Y(s.Surface - Profile.HalfHeight); Y(s.Surface + Profile.HalfHeight); }
        foreach (var fire in s.Fires)
        {
            X(fire.Left); X(fire.Right); X(fire.Left - fire.Range); X(fire.Right + fire.Range);
            X(fire.Left - fire.Range - 50); X(fire.Right + fire.Range + 50); Y(fire.Bottom); Y(fire.Top);
        }
        foreach (var c in Combat.Known)
        {
            if (c.Room != h || d.LengthSquared() < 0.001f) { continue; }
            float t = Vector2.Dot(c.Local - a, d) / d.LengthSquared();
            float r = CombatCost.Range * CombatCost.Range - Vector2.DistanceSquared(a + d * t, c.Local);
            if (r <= 0) { continue; }
            float dt = MathF.Sqrt(r / d.LengthSquared());
            Cut(t - dt); Cut(t); Cut(t + dt);
        }
        var span = CollectionsMarshal.AsSpan(cuts);
        span.Sort();
        for (int i = 1; i < span.Length; i++)
        {
            float width = span[i] - span[i - 1];
            if (width <= 0) { continue; }
            var p = a + d * ((span[i] + span[i - 1]) * 0.5f);
            float dt = distance * width / (s.Water > 0 && p.Y < s.Surface ? swimSpeed : drySpeed);
            var value = At(h, s, p);
            cost.Environment += new EnvironmentCost(value.Flooding * dt, value.Combat * dt, value.Fire * dt, value.Pressure * dt);
        }
    }

    private static bool HasDangerousItem(Hull room)
    {
        foreach (var item in Item.DangerousItems)
        {
            if (item.CurrentHull == room) { return true; }
        }
        return false;
    }

    internal void AddLines(Hull room, List<Portal> lines)
    {
        var s = Room(room);
        var center = room.WorldPosition;
        float x = room.Rect.Width * 0.5f, y = room.Rect.Height * 0.5f;
        Portal Horizontal(float height) => new(center + new Vector2(-x, height), center + new Vector2(x, height));
        Portal Vertical(float offset) => new(center + new Vector2(offset, -y), center + new Vector2(offset, y));
        if (s.Water > 0 && s.Water < 1) { lines.Add(Horizontal(s.Surface)); }
        foreach (var f in s.Fires)
        {
            lines.Add(Vertical(f.Left - f.Range - 51));
            lines.Add(Vertical(f.Right + f.Range + 51));
            if (f.Bottom > -y) { lines.Add(Horizontal(f.Bottom - 1)); }
        }
        foreach (var c in Combat.Known)
        {
            if (c.Room != room) { continue; }
            lines.Add(Horizontal(c.Local.Y - CombatCost.Range));
            lines.Add(Horizontal(c.Local.Y + CombatCost.Range));
            lines.Add(Vertical(c.Local.X - CombatCost.Range));
            lines.Add(Vertical(c.Local.X + CombatCost.Range));
        }
    }
}
