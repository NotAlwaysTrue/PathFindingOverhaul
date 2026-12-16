using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

public enum NavQueryType : byte { Humanoid, Creature, Vessel }
public enum NavQueryKind : byte { ProjectPoint, CanTraverse, IsReachable, GetPathCost, FindPath, QueryLocalMesh }
public enum NavQueryMode : byte { LowLatency, Throughput }
public enum NavQueryStatus : byte
{
    Success, NotReady, InvalidInput, NoProjection, Unreachable, QueueFull, BudgetExceeded,
    Cancelled, RoundEnded, InternalError
}
public enum NavOperation : byte { None, Manual, Button, Controller, Ladder }

/// <summary>Signed offsets in display units, positive Y up.</summary>
public readonly record struct NavBounds(float Left, float Bottom, float Right, float Top)
{
    internal Vector2 Low => new(Left, Bottom);
    internal Vector2 High => new(Right, Top);
    internal bool Valid => Left < Right && Bottom < Top && float.IsFinite(Left + Bottom + Right + Top)
        && Low.LengthSquared() < 1e12f && High.LengthSquared() < 1e12f;
    internal NavBounds Expand(float margin) => new(Left - margin, Bottom - margin, Right + margin, Top + margin);
    internal static NavBounds Centered(Vector2 size) => new(-size.X/2, -size.Y/2, size.X/2, size.Y/2);
}

public readonly record struct NavQueryProfile(NavQueryType Type)
{
    public float Width { get; init; }
    public float Height { get; init; }
    public Vector2 GroundedSize { get; init; }
    public Vector2 SwimSize { get; init; }
    public Vector2 CrouchSize { get; init; }
    public float GroundCenterHeight { get; init; }
    public float CrouchCenterHeight { get; init; }
    public bool CanWalk { get; init; }
    public bool CanSwim { get; init; }
    public bool CanCrouch { get; init; }
    public bool CanInteract { get; init; }
    public bool CanOpenDoors { get; init; }
    public bool CanUseButtons { get; init; }
    public bool CanUseControllers { get; init; }
    public bool CanClimb { get; init; }
    public float InteractionRange { get; init; }
    public string? Species { get; init; }
    public NavBounds Bounds { get; init; }
    public NavBounds? DockedBounds { get; init; }
    public ushort? VesselId { get; init; }
    public float SafetyMargin { get; init; }
}

public readonly record struct NavQueryRequest(NavQueryKind Kind, NavQueryProfile Profile,
    Vector2 Start, Vector2 End = default, float Radius = 256, int MaxFaces = 512);

public sealed record NavQueryOptions(NavQueryMode Mode = NavQueryMode.LowLatency,
    int MaxExpansions = 0, TimeSpan Timeout = default);

public sealed record NavQuerySettings(int Workers = 0, int QueueCapacity = 256,
    int MaxRetainedFrames = 16, int ChunkSize = 16);

public readonly record struct NavInteraction(NavOperation Method, Vector2 Position, ushort ObjectId, ushort PassageId);
public readonly record struct NavPathNode(Vector2 Position, long FaceId, NavTag Tags, NavAction Action,
    ushort? SubmarineId, ushort? HullId, NavInteraction? Interaction, float Cost);
public readonly record struct NavMeshEdge(long ToFaceId, Vector2 A, Vector2 B, bool Traversable,
    NavAction Action, NavInteraction? Interaction, ushort? PassageId);
public readonly record struct NavMeshFace(long FaceId, Vector2 A, Vector2 B, Vector2 C, NavTag Tags,
    ushort? SubmarineId, ushort? HullId, bool Traversable, IReadOnlyList<NavMeshEdge> Edges);

public sealed record NavQueryResult(NavQueryStatus Status, long RoundId, long SubmitFrame, long SnapshotFrame)
{
    public bool Success => Status == NavQueryStatus.Success;
    public Vector2? Point { get; init; }
    public float Cost { get; init; } = float.PositiveInfinity;
    public IReadOnlyList<NavPathNode> Path { get; init; } = Array.Empty<NavPathNode>();
    public IReadOnlyList<NavMeshFace> Faces { get; init; } = Array.Empty<NavMeshFace>();
    public bool Truncated { get; init; }
}

public readonly record struct NavQueryStatistics(int Workers, int QueueDepth, int Active, int RetainedFrames,
    long Completed, double QueriesPerSecond, double MeanLatencyMs, double LastSnapshotMs, long SnapshotBytes,
    long WorkerAllocatedBytes, long CaptureFailures);

/// <summary>Own a session for as long as queries are needed. The last Dispose stops capture and workers.</summary>
public sealed class NavQuerySession : IDisposable
{
    private QueryPool? pool;
    internal NavQuerySession(QueryPool pool) => this.pool = pool;
    public void Dispose() => NavMeshQuery.Release(Interlocked.Exchange(ref pool, null));
}

/// <summary>Thread-safe queries in world display units. Await asynchronously, never block the simulation thread.</summary>
public static class NavMeshQuery
{
    private static readonly object sync = new();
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
        Single(new(NavQueryKind.ProjectPoint, profile, point, Radius: radius), options, cancellationToken);

    public static Task<NavQueryResult> CanTraverseAsync(NavQueryProfile profile, Vector2 start, Vector2 end,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        Single(new(NavQueryKind.CanTraverse, profile, start, end), options, cancellationToken);

    public static Task<NavQueryResult> IsReachableAsync(NavQueryProfile profile, Vector2 start, Vector2 end,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        Single(new(NavQueryKind.IsReachable, profile, start, end), options, cancellationToken);

    public static Task<NavQueryResult> GetPathCostAsync(NavQueryProfile profile, Vector2 start, Vector2 end,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        Single(new(NavQueryKind.GetPathCost, profile, start, end), options, cancellationToken);

    public static Task<NavQueryResult> FindPathAsync(NavQueryProfile profile, Vector2 start, Vector2 end,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        Single(new(NavQueryKind.FindPath, profile, start, end), options, cancellationToken);

    public static Task<NavQueryResult> QueryLocalMeshAsync(NavQueryProfile profile, Vector2 center, float radius,
        int maxFaces = 512, NavQueryOptions? options = null, CancellationToken cancellationToken = default) =>
        Single(new(NavQueryKind.QueryLocalMesh, profile, center, Radius: radius, MaxFaces: maxFaces), options, cancellationToken);

    private static async Task<NavQueryResult> Single(NavQueryRequest request, NavQueryOptions? options, CancellationToken token)
        => (await QueryBatchAsync(new[] { request }, options, token).ConfigureAwait(false))[0];

    public static Task<NavQueryResult[]> QueryBatchAsync(IReadOnlyList<NavQueryRequest> requests,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(requests);
        var owner = Volatile.Read(ref current);
        if (requests.Count == 0) { return Task.FromResult(Array.Empty<NavQueryResult>()); }
        if (owner == null)
        {
            var status = cancellationToken.IsCancellationRequested ? NavQueryStatus.Cancelled : NavQueryStatus.NotReady;
            return Task.FromResult(Enumerable.Repeat(new NavQueryResult(status, Volatile.Read(ref round), 0, 0), requests.Count).ToArray());
        }
        return owner.Submit(requests, options ?? new(), cancellationToken);
    }
}