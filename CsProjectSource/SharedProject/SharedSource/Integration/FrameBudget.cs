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
    private readonly record struct Waiter(IndoorsSteeringManager Manager, AIObjective Task, long Tick);
    private static readonly List<Waiter> waiting = new();
    private static IndoorsSteeringManager? reserved;
    private static double frame;
    private static long initialQueries;

    internal static void Clear()
    {
        waiting.Clear();
        reserved = null;
        frame = double.NaN;
        initialQueries = 0;
    }

    private static AIObjective? Emergency(IndoorsSteeringManager manager) =>
        manager.character is { Removed: false, IsDead: false, AIController: HumanAIController ai } &&
        ai.PathSteering == manager && ai.ObjectiveManager.CurrentObjective is
            { Abandon: false, Priority: >= AIObjectiveManager.EmergencyObjectivePriority } task ? task : null;

    private static void BeginFrame()
    {
        if (frame == Timing.TotalTime) { return; }
        frame = Timing.TotalTime;
        initialQueries = NavigationMetrics.Queries;
        // Preserve arrival order only while the same emergency keeps retrying.
        for (int i = waiting.Count - 1; i >= 0; i--)
        {
            var w = waiting[i];
            if (w.Tick != SimulationTime.Ticks - 1 || Emergency(w.Manager) != w.Task ||
                w.Manager.CurrentPath is { Finished: false, Unreachable: false })
            { waiting.RemoveAt(i); }
        }
        reserved = waiting.Count > 0 ? waiting[0].Manager : null;
    }

    internal static bool Available => CanSeek(null);

    // Only steering without a usable path may claim the fourth slot.
    // All callers, including the oldest waiter, still obey both time limits.
    internal static bool CanSeek(IndoorsSteeringManager? request)
    {
        BeginFrame();
        int limit = reserved == null || request == reserved ? QueryLimit : QueryLimit - 1;
        bool full = NavigationMetrics.Queries - initialQueries >= limit;
        if (!full && SimulationTime.HasTime) { return true; }
        if (request != null && (full || waiting.Count > 0) && Emergency(request) is { } task)
        {
            var entry = new Waiter(request, task, SimulationTime.Ticks);
            for (int i = 0; i < waiting.Count; i++)
            {
                if (waiting[i].Manager != request) { continue; }
                waiting[i] = entry;
                return false;
            }
            if (full) { waiting.Add(entry); }
        }
        return false;
    }

    // Release only after retry throttling, just before vanilla requests the path.
    internal static void Serving(IndoorsSteeringManager manager)
    {
        if (reserved == manager) { reserved = null; }
        for (int i = 0; i < waiting.Count; i++)
        {
            if (waiting[i].Manager == manager) { waiting.RemoveAt(i); return; }
        }
    }
}
