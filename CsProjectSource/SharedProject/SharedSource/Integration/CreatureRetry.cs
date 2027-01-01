using Barotrauma;
using FarseerPhysics;
using Microsoft.Xna.Framework;
using System.Runtime.CompilerServices;

namespace PathFindingOverhaul;

// Only live movement requests can wait. A standalone feasibility query
// must always see the current world and get its own result.
internal static class CreatureRetry
{
    private static readonly ConditionalWeakTable<IndoorsSteeringManager,List<Failure>> history = new();

    private readonly record struct Intent(AITarget Target, Hull Origin, Hull? Destination,
        Structure? Wall, int Section, bool Climb, AIState State, float Width, float Outside, bool Visible,
        Delegate? Start, Delegate? Edge, Delegate? Node);

    private readonly record struct Gate(Gap Gap, int State, bool Open)
    {
        internal bool Changed => Gap.Removed || Gap.IsDisabled ||
            Open != (Gap.ConnectedDoor?.CanBeTraversed == true) || State != RouteRecord.DoorState(Gap);
    }

    private sealed class Failure(Intent intent, Vector2 from, Vector2 goal)
    {
        internal readonly Intent Key = intent;
        internal readonly Vector2 From = from, Goal = goal;
        internal double Due;
        internal double Interval;
        internal long Permissions, Breaches, Revision, Docking;
        internal readonly List<Gate> Gates = [];
        internal bool Changed(Character actor)
        {
            var world = NavigationWorld.Instance;
            if (Revision != world.QueryRevision || Docking != world.DockingRevision ||
                Breaches != world.BreachRevision || Permissions != world.DoorRevision(actor)) { return true; }
            foreach (var gate in Gates) { if (gate.Changed) { return true; } }
            return false;
        }
    }

    internal static void Clear() => history.Clear();

    private static Intent? Request(IndoorsSteeringManager manager, Vector2 goal, float width,
        float outside, bool visible, Delegate? start)
    {
        var actor = manager.character;
        if (actor is not { AIController: EnemyAIController { SelectedAiTarget: { } target } ai,
                CurrentHull: { } origin, Submarine: { } host } ||
            !(PetNavigation.Pursuing(actor,host) || PetNavigation.Applies(actor,host))) { return null; }
        var wall = ai.wallTarget;
        var destination = Hull.FindHull(ConvertUnits.ToDisplayUnits(goal) + host.Position);
        var finder = manager.PathFinder;
        return new(target,origin,destination,wall?.Structure,wall?.SectionIndex ?? -1,
            actor.CanClimb,ai.State,width,outside,visible,start,finder.GetNodePenalty,finder.GetSingleNodePenalty);
    }

    // Several targets can alternate while a creature chooses a wall to
    // attack. One new target must not erase all the other deadlines.
    private static Failure? Find(List<Failure> list, Intent key, Character actor, Vector2 goal)
    {
        for (int i = list.Count - 1; i >= 0; i--)
        {
            var item = list[i];
            if (item.Key.Target != key.Target || item.Key.Wall != key.Wall || item.Key.Section != key.Section)
            { continue; }
            if (item.Key == key && Vector2.DistanceSquared(item.From,actor.SimPosition) < 0.25f &&
                Vector2.DistanceSquared(item.Goal,goal) < 0.04f * 0.04f && !item.Changed(actor))
            { return item; }
            list.RemoveAt(i);
        }
        return null;
    }

    internal static bool Waiting(IndoorsSteeringManager manager, Vector2 goal, float width,
        float outside, bool visible, Delegate? start)
    {
        if (!history.TryGetValue(manager,out var list) || list.Count == 0 ||
            Request(manager,goal,width,outside,visible,start) is not { } key) { return false; }
        int count = list.Count;
        var item = Find(list,key,manager.character,goal);
        if (item != null && Timing.TotalTime < item.Due) { return true; }
        // An unrelated old deadline must not disable ordinary throttling
        // for a new target (for example a wall with no valid endpoint).
        if (item == null && list.Count == count) { return false; }
        // Vanilla may still be counting down after the previous failure.
        manager.findPathTimer = -1;
        return false;
    }

    internal static void Observe(IndoorsSteeringManager manager, Vector2 goal, float width,
        float outside, bool visible, Delegate? start, SteeringPath result, SearchBudget budget)
    {
        if (budget.Exhausted || result.Unreachable && budget.FailedRooms == null ||
            Navigator.Routes.TryGetValue(result,out var route) && route.HasContinuation ||
            !result.Unreachable && !history.TryGetValue(manager,out _) ||
            Request(manager,goal,width,outside,visible,start) is not { } key) { return; }
        var actor = manager.character;
        var list = history.GetOrCreateValue(manager);
        var old = Find(list,key,actor,goal);
        if (old != null) { list.Remove(old); }
        if (!result.Unreachable) { return; }
        var failure = old ?? new Failure(key,actor.SimPosition,goal);
        var world = NavigationWorld.Instance;
        failure.Interval = old == null ? 0.25 : Math.Min(4,old.Interval * 2);
        failure.Due = Timing.TotalTime + failure.Interval;
        failure.Revision = world.QueryRevision;
        failure.Breaches = world.BreachRevision;
        failure.Docking = world.DockingRevision;
        failure.Permissions = world.DoorRevision(actor);
        failure.Gates.Clear();
        foreach (var room in budget.FailedRooms!)
        {
            foreach (var gap in room.ConnectedGaps)
            {
                if (!gap.Removed && !gap.IsDisabled && gap.ConnectedDoor != null)
                { failure.Gates.Add(new(gap,RouteRecord.DoorState(gap),gap.ConnectedDoor.CanBeTraversed)); }
            }
        }
        if (list.Count >= 6) { list.RemoveAt(0); }
        list.Add(failure);
    }
}
