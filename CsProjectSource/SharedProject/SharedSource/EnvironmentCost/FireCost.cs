using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal readonly record struct FireCost(float Left, float Right, float Bottom, float Top, float Range)
{
    internal static FireCost From(FireSource fire, Hull room)
    {
        var p = fire.WorldPosition - room.WorldPosition;
        return new(p.X, p.X + fire.Size.X, p.Y - fire.Size.Y, Math.Max(room.Rect.Height / 2f, p.Y + fire.FlameHeight), fire.DamageRange);
    }

    internal static float BurnMultiplier(Character actor)
    {
        var burn = AfflictionPrefab.Burn;
        float total = 0;
        int visible = 0;
        // FireSource distributes damage over visible limbs but hits every attached limb.
        foreach (var limb in actor.AnimController.Limbs)
        {
            if (limb.IsSevered) { continue; }
            if (!limb.Hidden) { visible++; }
            float damage = Math.Clamp(1 - actor.CharacterHealth.GetResistance(burn, limb.type), 0, 1);
            if (damage == 0) { continue; }
            float probability = 1;
            foreach (var modifier in limb.DamageModifiers) { Apply(modifier, burn, ref damage, ref probability); }
            foreach (var sprite in limb.WearingItems)
            {
                foreach (var modifier in sprite.WearableComponent.DamageModifiers)
                {
                    Apply(modifier, burn, ref damage, ref probability);
                }
            }
            total += damage * probability;
        }
        return visible > 0 ? total / visible :
            Math.Clamp(1 - actor.CharacterHealth.GetResistance(burn, LimbType.Torso), 0, 1);
    }

    private static void Apply(DamageModifier modifier, AfflictionPrefab burn, ref float damage, ref float probability)
    {
        if (!modifier.MatchesAffliction(burn.Identifier, burn.AfflictionType)) { return; }
        // Limb.AddDamage shares one probability roll across all matching modifiers.
        probability = Math.Min(probability, Math.Max(0, modifier.ProbabilityMultiplier));
        // Future facing is unknown. Estimate directional protection by angular coverage.
        var sector = modifier.ArmorSector;
        float coverage = Math.Min(1, Math.Abs(sector.Y - sector.X) / 360f);
        damage *= MathHelper.Lerp(1, Math.Max(0, modifier.DamageMultiplier), coverage);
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
