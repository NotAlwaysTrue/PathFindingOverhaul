using Barotrauma;
using HarmonyLib;
using Microsoft.Xna.Framework;
using System.Runtime.CompilerServices;

namespace PathFindingOverhaul;

[HarmonyPatch(typeof(HumanAIController), nameof(HumanAIController.OnAttacked))]
internal sealed class CombatCost
{
    internal const float Range = 400;
    internal readonly record struct Contact(Hull Room, Vector2 Local, Character? Enemy, double Time, float Intensity)
    {
        internal float Strength => Intensity * Math.Clamp(1 - (float)(Timing.TotalTime - Time) / 3, 0, 1);
    }

    private static readonly ConditionalWeakTable<Character, CombatCost> observers = new();
    // Only physical room membership is shared. Friendliness, visibility and
    // fading contacts remain private to each observer.
    private static readonly Dictionary<Hull, List<Character>> occupants = new();
    private static readonly Stack<List<Character>> spare = new();
    private static double captured = -1;
    internal static void Clear()
    {
        observers.Clear();
        occupants.Clear();
        spare.Clear();
        captured = -1;
    }

    private static void CaptureRooms()
    {
        if (captured == Timing.TotalTime) { return; }
        captured = Timing.TotalTime;
        foreach (var list in occupants.Values) { list.Clear(); spare.Push(list); }
        occupants.Clear();
        foreach (var character in Character.CharacterList)
        {
            if (character.CurrentHull is not Hull hull || character.Removed) { continue; }
            if (!occupants.TryGetValue(hull, out var list))
            { occupants.Add(hull, list = spare.TryPop(out var reused) ? reused : []); }
            list.Add(character);
        }
    }
    internal readonly List<Contact> Known = [];
    internal int Version;
    private double next;
    private static void Postfix(HumanAIController __instance, Character attacker)
    {
        var c = __instance.Character;
        if (!NavigationSettings.Environment || GameMain.NetworkMember?.IsClient == true || c.CurrentHull is not Hull room ||
            attacker == null || __instance.IsFriendly(attacker)) { return; }
        // A hit reveals the position of the victim, not the hidden attacker.
        observers.GetOrCreateValue(c).Remember(room, c.WorldPosition, null);
    }
    private void Remember(Hull room, Vector2 at, Character? source, float intensity = 1)
    {
        var contact = new Contact(room, at - room.WorldPosition, source, Timing.TotalTime, intensity);
        Version++;
        for (int i = 0; i < Known.Count; i++)
        {
            if (Known[i].Enemy != source) { continue; }
            Known[i] = contact;
            return;
        }
        Known.Add(contact);
    }
    internal static CombatCost Peek(HumanAIController ai) => Peek(ai.Character);
    internal static CombatCost Peek(Character actor) =>
        observers.TryGetValue(actor,out var result) ? result : new();
    internal static CombatCost Observer(Character actor) => observers.GetOrCreateValue(actor);
    internal double NextObservation => next;

    internal static CombatCost For(HumanAIController ai)
    {
        var actor = ai.Character;
        var data = Observer(actor);
        if (data.next > Timing.TotalTime) { return data; }
        data.next = Timing.TotalTime + 0.2;
        data.Known.RemoveAll(static c => c.Room.Removed || c.Strength <= 0);
        CaptureRooms();
        if (actor.CurrentHull is Hull current) { data.Observe(ai, current); }
        foreach (var room in ai.VisibleHulls)
        {
            if (room != null && room != actor.CurrentHull) { data.Observe(ai, room); }
        }
        var hash = new HashCode();
        foreach (var contact in data.Known)
        {
            hash.Add(contact.Room.ID); hash.Add((int)(contact.Local.X / 32)); hash.Add((int)(contact.Local.Y / 32));
            hash.Add((int)(contact.Strength * 5));
        }
        data.Version = hash.ToHashCode();
        return data;
    }

    private void Observe(HumanAIController ai, Hull room)
    {
        if (!occupants.TryGetValue(room, out var candidates)) { return; }
        foreach (var other in candidates)
        {
            if (other == ai.Character || other.Removed || other.CurrentHull != room ||
                other.IsDead || other.IsIncapacitated || other.IsHandcuffed || other.InDetectable ||
                ai.IsFriendly(other) || !ai.Character.CanSeeTarget(other)) { continue; }
            bool fighting = other.AIController is EnemyAIController { IsInAggressiveState: true } ||
                other.AIController is HumanAIController opponent && opponent.ObjectiveManager.HasActiveObjective<AIObjectiveCombat>() ||
                ai.ObjectiveManager.GetLastActiveObjective<AIObjectiveCombat>()?.Enemy == other;
            Remember(room, other.WorldPosition, other, fighting ? 1 : 0.4f);
        }
    }
}
