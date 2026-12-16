using System.Runtime.CompilerServices;
using Barotrauma;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// Track the movement objective, not its path. A stuck character can
// receive several fresh paths without moving away from the obstruction.
[HarmonyPatch(typeof(HumanAIController), nameof(HumanAIController.Update))]
internal static class StuckRecovery
{
    private const float Radius = 40;
    private static readonly Identifier Message = "pfo.stuck".ToIdentifier();
    private static readonly ConditionalWeakTable<HumanAIController, Attempt> attempts = new();

    private sealed class Attempt
    {
        internal ISpatialEntity? Target;
        internal Submarine? Frame;
        internal Vector2 Anchor;
        internal float MovingTime;
        internal float IdleTime;
        internal int Count;
        internal double ReleaseAt;
        internal double LastUpdate;
    }

    internal static void Clear() => attempts.Clear();

    static void Postfix(HumanAIController __instance, float deltaTime)
    {
        if (!NavigationSettings.Crew || GameMain.NetworkMember is { IsClient: true }) { return; }
        var ai = __instance;
        var actor = ai.Character;
        if (HumanAIController.DisableCrewAI || !actor.IsBot || !actor.IsOnPlayerTeam ||
            actor.Removed || actor.IsDead || actor.IsIncapacitated || actor.IsForceRagdolled ||
            actor.SelectedBy != null || actor.SelectedCharacter != null || actor.SelectedItem != null ||
            actor.AnimController.overrideTargetMovement.HasValue || actor.AnimController.IsHangingWithRope ||
            ai.ObjectiveManager.GetActiveObjective() is not AIObjectiveGoTo
                { Abandon: false, IsCompleted: false, Target: { } target } move ||
            target is Entity { Removed: true })
        {
            if (attempts.TryGetValue(ai,out _)) { attempts.Remove(ai); }
            return;
        }

        double now = Timing.TotalTimeUnpaused;
        var state = attempts.GetOrCreateValue(ai);
        var position = actor.Position;
        var offset = position - state.Anchor;
        // The collider follows the torso down when a standing bot goes limp.
        // That change of posture alone must not count as escaping the spot.
        if (state.ReleaseAt > 0 && offset.Y < 0 && !actor.AnimController.InWater)
        {
            offset.Y = Math.Min(0,offset.Y + AgentShape.StandingHeight(actor.AnimController));
        }
        if (state.Target != target || state.Frame != actor.Submarine || now - state.LastUpdate > 1 ||
            offset.LengthSquared() > Radius * Radius)
        {
            state.Target = target;
            state.Frame = actor.Submarine;
            state.Anchor = position;
            state.Count = 0;
            state.MovingTime = state.IdleTime = 0;
            if (state.ReleaseAt > 0) { state.ReleaseAt = now; }
        }
        state.LastUpdate = now;

        // Use the game's one-tick bot input. Stopping the input releases
        // only our request, including on takeover, unload or a new order.
        if (state.ReleaseAt > 0)
        {
            if (now < state.ReleaseAt)
            {
                actor.SetInput(InputType.Ragdoll, hit: false, held: true);
                return;
            }
            state.ReleaseAt = 0;
            ai.PathSteering.ResetPath();
            ai.PathSteering.findPathTimer = -1;
            return;
        }

        if (!actor.CanMove || actor.IsRagdolled || actor.AnimController.TargetMovement.LengthSquared() < 0.01f)
        {
            state.IdleTime += deltaTime;
            if (state.IdleTime > 1) { state.MovingTime = 0; }
            return;
        }
        state.IdleTime = 0;
        state.MovingTime += deltaTime;
        // Cooldowns count time spent trying to move after getting up.
        float delay = state.Count switch { 0 => 10, 1 => 15, 2 => 8, _ => 3 };
        if (state.MovingTime < delay) { return; }
        state.MovingTime = 0;
        if (move.IsCloseEnough) { return; }

        state.Count++;
        state.ReleaseAt = now + (state.Count switch { 1 => 0.75, 2 => 2, 3 => 5, _ => double.PositiveInfinity });
        // Ask for help once, when the three timed attempts have failed.
        if (state.Count == 4)
        {
            var room = actor.CurrentHull?.DisplayName;
            var message = room == null || string.IsNullOrWhiteSpace(room.Value)
                ? TextManager.Get("pfo.stuck.noroom")
                : TextManager.GetWithVariable(Message, "[roomname]".ToIdentifier(), room);
            actor.Speak(message.Value, identifier: Message);
        }
        actor.SetInput(InputType.Ragdoll, hit: false, held: true);
    }
}
