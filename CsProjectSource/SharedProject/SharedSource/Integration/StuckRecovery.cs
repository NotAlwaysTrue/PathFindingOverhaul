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
    private const float InputGrace = 0.3f;
    private static readonly Identifier Message = "pfo.stuck".ToIdentifier();
    private static readonly ConditionalWeakTable<HumanAIController, Attempt> attempts = new();

    internal sealed class Attempt
    {
        internal ISpatialEntity? Target;
        internal AIObjectiveGoTo? Objective;
        internal Submarine? Frame;
        internal Vector2 Anchor;
        internal Vector2? StillPosition;
        internal double StillSince;
        internal double? PauseAt;
        internal float Furthest, PreviousFurthest;
        internal double NextSample;
        internal bool Advanced;
        internal double HoldingAt = -1;
        internal int Count;
        internal double ReleaseAt;
        internal double LastUpdate;
        internal void Track(AIObjectiveGoTo move, ISpatialEntity target, Submarine? frame,
            Vector2 position, Vector2 offset, double now)
        {
            if (Objective != move || Target != target || Frame != frame || now - LastUpdate > 1 ||
                offset.LengthSquared() > Radius * Radius)
            {
                Objective = move;
                Target = target;
                Frame = frame;
                Anchor = position;
                Count = 0;
                StillPosition = null;
                PauseAt = null;
                ReleaseAt = 0;
            }
            LastUpdate = now;
        }
    }

    internal static void Clear() => attempts.Clear();

    // At the obstacle the bot may steer against a current to stay in tool range.
    internal static void HoldPosition(HumanAIController ai)
        => attempts.GetOrCreateValue(ai).HoldingAt = Timing.TotalTimeUnpaused;

    private static bool HasDistantEndpoint(HumanAIController ai)
    {
        return ai.SteeringManager is IndoorsSteeringManager
            { CurrentPath: { Unreachable: false, Finished: false, Nodes.Count: > 0 } path } &&
            path.Nodes[^1] is { Removed: false } end &&
            Vector2.DistanceSquared(ai.Character.WorldPosition,end.WorldPosition) > Radius * Radius;
    }

    private static bool IsStalled(Attempt state, Character actor, double now)
    {
        var position = actor.Position;
        var movement = actor.AnimController.TargetMovement;
        if (!actor.AnimController.InWater && !actor.IsClimbing) { movement.Y = 0; }
        // Crossing the radius during a pause still ends the attempt.
        if (state.StillPosition is { } origin &&
            (Vector2.DistanceSquared(position,origin) > Radius * Radius || now - state.PauseAt > InputGrace))
        {
            state.StillPosition = null;
        }
        if (movement.LengthSquared() < 0.01f)
        {
            state.PauseAt ??= now;
            return false;
        }
        if (state.PauseAt is { } paused)
        {
            state.StillSince += now - paused;
            state.NextSample += now - paused;
            state.PauseAt = null;
        }
        if (state.StillPosition is not { } start)
        {
            state.StillPosition = position;
            state.StillSince = now;
            state.Furthest = state.PreviousFurthest = 0;
            state.Advanced = false;
            state.NextSample = now + 1;
            return false;
        }

        // Require two successive samples of new ground in the direction of
        // travel. A shove or repeated passes over the same spot don't qualify.
        var displacement = position - start;
        if (Vector2.Dot(displacement,movement) > 0)
        {
            state.Furthest = Math.Max(state.Furthest,displacement.Length());
        }
        if (now >= state.NextSample)
        {
            bool advancing = state.Furthest > state.PreviousFurthest + 0.1f;
            if (advancing && state.Advanced) { state.StillSince = now; }
            state.Advanced = advancing;
            state.PreviousFurthest = state.Furthest;
            state.NextSample = now + 1;
        }
        double delay = state.Count switch { 0 => 10, 1 => 15, 2 => 8, _ => 3 };
        return now - state.StillSince >= delay;
    }

    [HarmonyPriority(Priority.Last)]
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
        double interval = now - state.LastUpdate;
        state.Track(move,target,actor.Submarine,position,offset,now);

        // A partial route can end next to the bot even when the GoTo target
        // is far away. Recheck during recovery, including while awaiting help.
        if (!HasDistantEndpoint(ai))
        {
            state.StillPosition = null;
            if (state.ReleaseAt > 0) { attempts.Remove(ai); }
            return;
        }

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

        if (state.HoldingAt == now || !actor.CanMove || actor.IsRagdolled)
        {
            state.StillPosition = null;
            return;
        }
        if (interval > 1.5 * deltaTime) { state.StillPosition = null; }
        if (!IsStalled(state,actor,now)) { return; }
        state.StillPosition = null;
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
