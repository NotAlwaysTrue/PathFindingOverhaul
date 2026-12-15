using System.Diagnostics;
namespace PathFindingOverhaul;

internal static class NavigationMetrics
{
    internal static readonly TimingSamples Snapshots = new(), Evaluation = new(), Solving = new(), Formation = new(), Local = new();
    internal static long Reviews, Replans;
    private static readonly TimingSamples readyQueries = new();
    private static long loadingCount, readyCount;
    private static double loadingPeak, readyPeak, firstCrew = -1;
    internal static void RecordQuery(bool ready, bool crew, double ms)
    {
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
        $"Before mesh ready {loadingCount} queries, peak {loadingPeak:F2} ms. " +
        $"Ready {readyCount} queries, P95 {readyQueries.P95:F2} ms, peak {readyPeak:F2} ms. " +
        (firstCrew < 0 ? "First crew pending. " : $"First crew {firstCrew:F2} ms. ");
    private static double localMs;
    internal static void EndTick() { if (localMs > 0) { Local.Add(localMs); localMs = 0; } }
    internal static void Clear()
    {
        Snapshots.Clear(); Evaluation.Clear(); Solving.Clear(); Formation.Clear(); Local.Clear();
        Reviews = Replans = 0; localMs = 0;
        readyQueries.Clear();
        loadingCount = readyCount = 0;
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
