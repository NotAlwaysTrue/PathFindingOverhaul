using System.Diagnostics;

namespace PathFindingOverhaul;

internal sealed class TimingSamples
{
    private readonly double[] values = new double[512];
    private int count, next;

    internal void Add(double milliseconds)
    {
        values[next] = milliseconds;
        next = (next + 1) % values.Length;
        count = Math.Min(count + 1, values.Length);
    }

    internal void Clear() => next = count = 0;

    internal double P95 => count == 0 ? 0 :
        values.Take(count).Order().ElementAt((int)Math.Ceiling(count * 0.95) - 1);
}

internal static class NavigationMetrics
{
    internal static readonly TimingSamples Snapshots = new(), Evaluation = new(), Solving = new(), Formation = new(), Local = new();
    internal static long Reviews, Replans;
    private static readonly TimingSamples queries = new(), readyQueries = new(), ticks = new();
    private static long overBudget, navigationOverBudget;
    private static double peak, navigationPeak;
    private static long loadingCount, readyCount;
    private static double loadingPeak, readyPeak, firstCrew = -1;

    internal static long ExcessQueries, DelayedResets, WiringHits;
    internal static long Queries => loadingCount + readyCount;

    internal static void RecordQuery(bool ready, bool crew, double ms)
    {
        queries.Add(ms);
        if (!ready)
        {
            loadingCount++;
            loadingPeak = Math.Max(loadingPeak, ms);
            return;
        }
        readyCount++;
        readyQueries.Add(ms);
        readyPeak = Math.Max(readyPeak, ms);
        if (crew && firstCrew < 0) { firstCrew = ms; }
    }

    internal static string QueryStats =>
        $"Path query P95 {queries.P95:F2} ms ({Queries} queries). " +
        $"Queries beyond frame limit {ExcessQueries}, repeated resets delayed {DelayedResets}, wiring scans saved {WiringHits}. ";

    internal static string ReadyStats =>
        $"Before mesh ready {loadingCount} queries, peak {loadingPeak:F2} ms. " +
        $"Ready {readyCount} queries, P95 {readyQueries.P95:F2} ms, peak {readyPeak:F2} ms. " +
        (firstCrew < 0 ? "First crew pending. " : $"First crew {firstCrew:F2} ms. ");

    private static double localMs;
    internal static void EndTick(double ms, double navigationMs)
    {
        ticks.Add(ms);
        if (ms > 16) { overBudget++; }
        peak = Math.Max(peak, ms);
        if (navigationMs > 16) { navigationOverBudget++; }
        navigationPeak = Math.Max(navigationPeak, navigationMs);
        if (localMs > 0) { Local.Add(localMs); localMs = 0; }
    }

    internal static string TickStats =>
        $"Simulation update P95 {ticks.P95:F2} ms, peak {peak:F2} ms; " +
        $"{overBudget}/{SimulationTime.Ticks} ticks over 16 ms. Timed navigation peak {navigationPeak:F2} ms, " +
        $"{navigationOverBudget} ticks over 16 ms. ";

    internal static void Clear()
    {
        Snapshots.Clear(); Evaluation.Clear(); Solving.Clear(); Formation.Clear(); Local.Clear();
        Reviews = Replans = 0; localMs = 0;
        queries.Clear(); readyQueries.Clear(); ticks.Clear();
        overBudget = navigationOverBudget = 0;
        peak = navigationPeak = 0;
        loadingCount = readyCount = 0;
        ExcessQueries = DelayedResets = WiringHits = 0;
        loadingPeak = readyPeak = 0;
        firstCrew = -1;
    }

    internal readonly struct Sample(TimingSamples samples) : IDisposable
    {
        private readonly long start = Stopwatch.GetTimestamp();
        public void Dispose()
        {
            double ms = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
            samples.Add(ms);
            if (samples == Solving || samples == Formation) { localMs += ms; }
        }
    }

    internal static string Stats => $"Environment P95 snapshot {Snapshots.P95:F4} ms, edge {Evaluation.P95:F4} ms, " +
        $"reviews {Reviews}, replans {Replans}. Avoidance P95 {Solving.P95:F4} ms, formation {Formation.P95:F4} ms, " +
        $"combined active tick {Local.P95:F4} ms.";
}
