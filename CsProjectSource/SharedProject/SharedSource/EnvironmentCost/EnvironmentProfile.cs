using Barotrauma;

namespace PathFindingRework;

internal readonly record struct EnvironmentProfile(Character Actor, float Air, float Burn, float Protection,
    Character? Enemy, Hull? Extinguish, float HalfHeight)
{
    internal const float FloodWeight = 3, CombatWeight = 6, FireWeight = 12, PressureWeight = 30;
    internal static EnvironmentProfile For(HumanAIController ai)
    {
        var c = ai.Character;
        float air = !c.NeedsAir || HumanAIController.HasDivingSuit(c, 0.01f, requireSuitablePressureProtection: false) ||
            HumanAIController.HasDivingMask(c, 0.01f) ? 0 :
            Math.Clamp(1 - c.CharacterHealth.OxygenLowResistance, 0, 1);
        float burn = Math.Clamp(1 - c.CharacterHealth.GetResistance(AfflictionPrefab.Burn, LimbType.Torso), 0, 1);
        var tasks = ai.ObjectiveManager;
        return new(c, air, burn, c.IsImmuneToPressure ? float.MaxValue : c.PressureProtection,
            tasks?.GetLastActiveObjective<AIObjectiveCombat>()?.Enemy,
            tasks?.GetLastActiveObjective<AIObjectiveExtinguishFire>()?.targetHull,
            Math.Max(1, FarseerPhysics.ConvertUnits.ToDisplayUnits(ai.ColliderLength) * 0.5f));
    }
}