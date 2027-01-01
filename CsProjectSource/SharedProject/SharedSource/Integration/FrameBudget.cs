using System.Diagnostics;
using Barotrauma;
using HarmonyLib;

namespace PathFindingOverhaul;

[HarmonyPatch(typeof(GameScreen), nameof(GameScreen.Update))]
internal static class SimulationTime
{
    internal static long Ticks;
    private static long tickStart, navigationTicks, sectionStart;
    private static int depth;
    internal readonly struct Section : IDisposable
    {
        public Section() { if (depth++ == 0) { sectionStart = Stopwatch.GetTimestamp(); } }
        public void Dispose() { if (--depth == 0) { navigationTicks += Stopwatch.GetTimestamp() - sectionStart; } }
    }
    internal static bool HasTime => tickStart == 0 ||
        (Stopwatch.GetElapsedTime(tickStart).TotalMilliseconds < 13 &&
        (navigationTicks + (depth == 0 ? 0 : Stopwatch.GetTimestamp() - sectionStart)) < Stopwatch.Frequency * 0.002);
    internal static void Clear() => Ticks = 0;
    [HarmonyPriority(Priority.First)]
    static void Prefix(out long __state)
    {
        VesselNavigation.BindThread();
        NavMeshQuery.BeginFrame();
        tickStart = __state = Stopwatch.GetTimestamp();
        navigationTicks = 0;
    }
    [HarmonyPriority(Priority.Last)]
    static void Postfix(long __state)
    {
        NavMeshQuery.EndFrame();
        double ms = Stopwatch.GetElapsedTime(__state).TotalMilliseconds;
        Ticks++;
        NavigationMetrics.EndTick(ms, navigationTicks * 1000.0 / Stopwatch.Frequency);
        tickStart = 0;
    }
}

internal static class FrameBudget
{
    private const int QueryLimit = 4;
    private const int EmergencyBurst = 3;
    private readonly record struct Waiter(IndoorsSteeringManager Manager, AIObjective Task, long Tick,
        SteeringPath? Continuation);
    private static readonly List<Waiter> waiting = new();
    private readonly record struct CreatureWaiter(IndoorsSteeringManager Manager, AITarget? Target, long Tick);
    private static readonly List<CreatureWaiter> creatures = new();
    private static IndoorsSteeringManager? reserved;
    private static double frame = double.NaN;
    private static int started, urgentServed;

    internal static void Clear()
    {
        waiting.Clear();
        creatures.Clear();
        reserved = null;
        frame = double.NaN;
        started = urgentServed = 0;
    }

    private static AIObjective? CurrentTask(IndoorsSteeringManager manager) =>
        manager.character is { Removed: false, IsDead: false, AIController: HumanAIController ai } &&
        ai.PathSteering == manager && ai.ObjectiveManager.CurrentObjective is
            { Abandon: false } task ? task : null;

    private static bool Urgent(AIObjective task) => task.Priority >= AIObjectiveManager.EmergencyObjectivePriority;

    private static void BeginFrame()
    {
        if (frame == Timing.TotalTime) { return; }
        frame = Timing.TotalTime;
        started = 0;
        for (int i = creatures.Count - 1; i >= 0; i--)
        {
            var entry = creatures[i];
            if (entry.Tick + 1 < SimulationTime.Ticks ||
                entry.Manager.character is not { Removed: false, IsDead: false, AIController: EnemyAIController ai } ||
                ai.PathSteering != entry.Manager || ai.SelectedAiTarget != entry.Target)
            { creatures.RemoveAt(i); }
        }
        // One reservation shared by both queues. Keep FIFO order within each
        // priority and bound the number of urgent turns ahead of ordinary work.
        IndoorsSteeringManager? urgent = null, ordinary = null;
        for (int i = waiting.Count - 1; i >= 0; i--)
        {
            var w = waiting[i];
            if (w.Tick != SimulationTime.Ticks - 1 || CurrentTask(w.Manager) != w.Task ||
                (w.Continuation != null ? w.Manager.CurrentPath != w.Continuation :
                    w.Manager.CurrentPath is { Finished: false, Unreachable: false }))
            { waiting.RemoveAt(i); continue; }
            if (Urgent(w.Task)) { urgent = w.Manager; }
            else { ordinary = w.Manager; }
        }
        if (ordinary == null) { urgentServed = 0; }
        reserved = urgentServed >= EmergencyBurst ? ordinary : urgent ?? ordinary;
    }

    internal static bool Available => CanSeek(null);

    // A synchronous FindPath cannot be queued or given an unfinished route.
    // Charge on entry so even the first query of a tick and callbacks nested
    // inside it reduce the work that steering and optional reviews can start.
    internal static void StartQuery()
    {
        BeginFrame();
        if (++started > QueryLimit) { NavigationMetrics.ExcessQueries++; }
    }

    // Only mandatory steering and unfinished searches may claim the fourth slot.
    // All callers, including the oldest waiter, still obey both time limits.
    internal static bool CanSeek(IndoorsSteeringManager? request, SteeringPath? continuation = null)
    {
        BeginFrame();
        // Early synchronous callers may already have spent all four slots.
        bool full = started >= (reserved == null ? QueryLimit : QueryLimit - 1);
        if (full && request == null) { return false; }
        bool time = SimulationTime.HasTime;
        // Queue only active steering calls. Do not dispatch a stored request:
        // the current call owns the live goal, callbacks and clearance.
        // Repeated calls keep their slot. Once served, a continuing actor
        // joins the tail behind its peers on the next budget miss.
        if (request?.character?.AIController is EnemyAIController enemy)
        {
            bool available = !full && time && (reserved == null || CurrentTask(reserved) is not { } taskAhead ||
                !Urgent(taskAhead));
            if (creatures.Count == 0 && available) { return true; }
            var entry = new CreatureWaiter(request,enemy.SelectedAiTarget,SimulationTime.Ticks);
            for (int i = 0; i < creatures.Count; i++)
            {
                if (creatures[i].Manager != request) { continue; }
                creatures[i] = entry;
                return i == 0 && available;
            }
            creatures.Add(entry);
            return false;
        }
        if (!full && time) { return true; }
        if (request != null && CurrentTask(request) is { } task)
        {
            var entry = new Waiter(request, task, SimulationTime.Ticks, continuation);
            for (int i = 0; i < waiting.Count; i++)
            {
                if (waiting[i].Manager != request) { continue; }
                if (request == reserved && waiting[i].Task == task && waiting[i].Continuation == continuation && time)
                { return true; }
                waiting[i] = entry;
                return false;
            }
            if (full || !time && Urgent(task)) { waiting.Add(entry); }
        }
        return false;
    }

    // Release only after retry throttling, just before vanilla requests the path.
    internal static void Serving(IndoorsSteeringManager manager)
    {
        if (manager.character?.AIController is EnemyAIController)
        {
            if (creatures.Count != 0 && creatures[0].Manager == manager) { creatures.RemoveAt(0); }
            return;
        }
        for (int i = 0; i < waiting.Count; i++)
        {
            if (waiting[i].Manager != manager) { continue; }
            if (reserved == manager)
            {
                reserved = null;
                urgentServed = Urgent(waiting[i].Task) ? Math.Min(EmergencyBurst,urgentServed + 1) : 0;
            }
            waiting.RemoveAt(i);
            return;
        }
    }
}
