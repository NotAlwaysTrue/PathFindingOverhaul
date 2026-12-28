using System.Numerics;

namespace PathFindingOverhaul;

public readonly record struct NavQueryStatistics(int Workers, int QueueDepth, int Active, int RetainedFrames,
    long Completed, double QueriesPerSecond, double MeanLatencyMs, double LastSnapshotMs, long SnapshotBytes,
    long WorkerAllocatedBytes, long CaptureFailures);

/// <summary>Own a session for as long as queries are needed. The last Dispose stops capture and workers.</summary>
public sealed class NavQuerySession : IDisposable
{
    private QueryPool? pool;
    internal NavQuerySession(QueryPool pool) => this.pool = pool;
    public bool Active => pool != null && NavMeshQuery.Owns(pool);
    public bool Ready => pool?.Ready == true && Active;
    public void Dispose() => NavMeshQuery.Release(Interlocked.Exchange(ref pool, null));
}

/// <summary>Thread-safe queries in world display units. Await asynchronously, never block the simulation thread.</summary>
public static partial class NavMeshQuery
{
    public const int ApiMajor = 3;
    public const string ApiVersion = "3.0.0-preview.2";
    public const int SegmentConstraintsVersion = 1;
    public static Type ContractType => typeof(NavQueryRequest);
    internal static bool Owns(QueryPool pool) => ReferenceEquals(Volatile.Read(ref current),pool);
    private static readonly object sync = new();
    private static readonly NavQueryOptions defaults = new();
    private static QueryPool? current;
    private static long round = 1, frame;
    private static int sessions;
    private static bool updating;

    public static NavQuerySession OpenSession(NavQuerySettings? settings = null)
    {
        lock (sync)
        {
            if (current != null && settings != null && current.Settings != settings)
            { throw new InvalidOperationException("An active query session has different settings."); }
            if (current == null)
            {
                current = new QueryPool(settings ?? new(), round);
                if (updating) { current.Begin(frame); }
            }
            sessions++;
            return new(current);
        }
    }

    public static long CurrentRoundId => Volatile.Read(ref round);
    public static long CurrentFrame => Volatile.Read(ref frame);
    public static NavQueryStatistics Statistics => Volatile.Read(ref current)?.Statistics ?? default;
    internal static void DockingChanged() => Volatile.Read(ref current)?.InvalidatePublishedFrame();

    internal static void Release(QueryPool? owner)
    {
        lock (sync)
        {
            if (owner == null || current != owner || --sessions != 0) { return; }
            current = null;
        }
        owner.Stop();
    }

    internal static void Reset()
    {
        QueryPool? previous;
        lock (sync)
        {
            previous = current;
            current = null;
            sessions = 0;
            round++;
            frame = 0;
            updating = false;
        }
        previous?.Stop();
    }

    internal static void BeginFrame()
    {
        lock (sync)
        {
            updating = true;
            frame++;
            current?.Begin(frame);
        }
    }

    internal static void EndFrame(QuerySnapshot? supplied = null)
    {
        QueryPool? owner;
        lock (sync)
        {
            updating = false;
            owner = current;
        }
        owner?.Publish(supplied);
    }

    public static Task<NavQueryResult> ProjectPointAsync(NavQueryProfile profile, Vector2 point, float radius = 256,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        QueryAsync(new(NavQueryKind.ProjectPoint, profile, point, Radius: radius), options, cancellationToken);

    public static Task<NavQueryResult> CanTraverseAsync(NavQueryProfile profile, Vector2 start, Vector2 end,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        QueryAsync(new(NavQueryKind.CanTraverse, profile, start, end), options, cancellationToken);

    public static Task<NavQueryResult> IsReachableAsync(NavQueryProfile profile, Vector2 start, Vector2 end,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        QueryAsync(new(NavQueryKind.IsReachable, profile, start, end), options, cancellationToken);

    public static Task<NavQueryResult> GetPathCostAsync(NavQueryProfile profile, Vector2 start, Vector2 end,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        QueryAsync(new(NavQueryKind.GetPathCost, profile, start, end), options, cancellationToken);

    public static Task<NavQueryResult> FindPathAsync(NavQueryProfile profile, Vector2 start, Vector2 end,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        QueryAsync(new(NavQueryKind.FindPath, profile, start, end), options, cancellationToken);

    public static Task<NavQueryResult> QueryLocalMeshAsync(NavQueryProfile profile, Vector2 center, float radius,
        int maxFaces = 512, NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        QueryAsync(new(NavQueryKind.QueryLocalMesh, profile, center, Radius: radius, MaxFaces: maxFaces), options, cancellationToken);

    /// <summary>Submit a single request with the same projection and passage options as a batch entry.</summary>
    public static async Task<NavQueryResult> QueryAsync(NavQueryRequest request, NavQueryOptions? options = null,
        CancellationToken cancellationToken = default)
    {
        var owner = Volatile.Read(ref current);
        if (owner == null) { return Unavailable(cancellationToken,request.RequestId); }
        return (await owner.Submit(new[] { request }, options ?? defaults, cancellationToken, owned:true)
            .ConfigureAwait(false))[0];
    }

    private static NavQueryResult Unavailable(CancellationToken token,long requestId) =>
        new(token.IsCancellationRequested ? NavQueryStatus.Cancelled : NavQueryStatus.NotReady, CurrentRoundId, 0, 0) { RequestId = requestId };

    public static Task<NavQueryResult[]> QueryBatchAsync(IReadOnlyList<NavQueryRequest> requests,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(requests);
        var owner = Volatile.Read(ref current);
        if (requests.Count == 0) { return Task.FromResult(Array.Empty<NavQueryResult>()); }
        if (owner == null)
        {
            return Task.FromResult(requests.Select(r => Unavailable(cancellationToken,r.RequestId)).ToArray());
        }
        return owner.Submit(requests, options ?? defaults, cancellationToken);
    }
}
