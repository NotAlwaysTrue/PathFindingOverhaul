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
[Flags]
public enum NavDestruction : byte
{
    None = 0, Door = 1, Wall = 2, Item = 4, LevelWall = 8, LevelObject = 16,
    All = Door | Wall | Item | LevelWall | LevelObject
}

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
    Vector2 Start, Vector2 End = default, float Radius = 256, int MaxFaces = 512)
{
    /// <summary>Skip this passage in route and mesh queries. Use the door item ID or the gap ID for a doorless opening.</summary>
    public ushort? ExcludedPassageId { get; init; }

    /// <summary>For humanoid FindPath only. Allow an approach to the first obstacle if ordinary routing fails.</summary>
    public NavDestruction AllowedDestruction { get; init; }
}

public sealed record NavQueryOptions(NavQueryMode Mode = NavQueryMode.LowLatency,
    int MaxExpansions = 0, TimeSpan Timeout = default);

public sealed record NavQuerySettings(int Workers = 0, int QueueCapacity = 256,
    int MaxRetainedFrames = 16, int ChunkSize = 16);

public readonly record struct NavInteraction(NavOperation Method, Vector2 Position, ushort ObjectId, ushort PassageId);
/// <summary>One proposed target. Terrain has no entity ID. Only structural walls have a section index.</summary>
public sealed record NavDestructionTarget(NavDestruction Kind, ushort? EntityId, int? Section, Vector2 AimPoint);
public readonly record struct NavPathNode(Vector2 Position, long FaceId, NavTag Tags, NavAction Action,
    ushort? SubmarineId, ushort? HullId, NavInteraction? Interaction, float Cost);
public readonly record struct NavMeshEdge(long ToFaceId, Vector2 A, Vector2 B, bool Traversable,
    NavAction Action, NavInteraction? Interaction, ushort? PassageId)
{
    /// <summary>The receiving passage of a docking edge, even if the hatch is already open.</summary>
    public ushort? ArrivalPassageId { get; init; }
}
public readonly record struct NavMeshFace(long FaceId, Vector2 A, Vector2 B, Vector2 C, NavTag Tags,
    ushort? SubmarineId, ushort? HullId, bool Traversable, IReadOnlyList<NavMeshEdge> Edges);

public sealed record NavQueryResult(NavQueryStatus Status, long RoundId, long SubmitFrame, long SnapshotFrame)
{
    public bool Success => Status == NavQueryStatus.Success;
    /// <summary>When present, Point, Cost and Path end at the working position. Requery after clearing.</summary>
    public NavDestructionTarget? DestructionTarget { get; init; }
    public bool IsPartial => DestructionTarget != null;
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
        if (owner == null) { return Unavailable(cancellationToken); }
        return (await owner.Submit(new[] { request }, options ?? defaults, cancellationToken, owned:true)
            .ConfigureAwait(false))[0];
    }

    private static NavQueryResult Unavailable(CancellationToken token) =>
        new(token.IsCancellationRequested ? NavQueryStatus.Cancelled : NavQueryStatus.NotReady, CurrentRoundId, 0, 0);

    public static Task<NavQueryResult[]> QueryBatchAsync(IReadOnlyList<NavQueryRequest> requests,
        NavQueryOptions? options = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(requests);
        var owner = Volatile.Read(ref current);
        if (requests.Count == 0) { return Task.FromResult(Array.Empty<NavQueryResult>()); }
        if (owner == null)
        {
            return Task.FromResult(Enumerable.Repeat(Unavailable(cancellationToken), requests.Count).ToArray());
        }
        return owner.Submit(requests, options ?? defaults, cancellationToken);
    }
}
