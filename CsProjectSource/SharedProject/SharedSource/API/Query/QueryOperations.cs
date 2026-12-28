using System.Numerics;

namespace PathFindingOverhaul;

public static partial class NavMeshQuery
{
    public static int ActiveSearches => Volatile.Read(ref current)?.SearchCount ?? 0;

    public static Task<SearchProgress> BeginSearchAsync(NavQueryRequest request,int expansions,
        NavQueryOptions? options = null,CancellationToken token = default) =>
        Volatile.Read(ref current)?.StartSearch(request,expansions,options ?? defaults,token)
        ?? Task.FromResult(new SearchProgress(Unavailable(token,request.RequestId),null));

    public static Task<SearchProgress> ContinueSearchAsync(SearchHandle handle,int expansions,CancellationToken token = default)
    {
        var pool = Volatile.Read(ref current);
        if (pool == null || pool.Identity != handle.Owner)
            return Task.FromResult(new SearchProgress(new(NavQueryStatus.RoundEnded,CurrentRoundId,CurrentFrame,0) { RequestId = handle.RequestId },null));
        return handle.Advance(expansions,CurrentFrame,token);
    }

    public static async Task<QuerySnapshot> ExportSnapshotAsync(CancellationToken token = default)
    {
        var snapshot = await Snapshot(token).ConfigureAwait(false);
        token.ThrowIfCancellationRequested();
        return snapshot.Map ?? throw new InvalidOperationException($"Snapshot unavailable ({snapshot.Status})");
    }

    private static Task<SnapshotResult> Snapshot(CancellationToken token) =>
        Volatile.Read(ref current)?.Snapshot(token) ?? Task.FromResult(new SnapshotResult(
            null, CurrentRoundId, 0, token.IsCancellationRequested ? NavQueryStatus.Cancelled : NavQueryStatus.NotReady));

    public static async Task<RouteValidation> ValidateRouteAsync(RouteHandle handle,int cursor,
        NavQueryRequest request,CancellationToken token = default)
    {
        var (map,round,frame,status) = await Snapshot(token).ConfigureAwait(false);
        if (map == null || handle.Read()?.Round != round)
        {
            if (map != null) status = NavQueryStatus.RoundEnded;
            return new(false,cursor,cursor-1,0,status.ToString(),null,0) { Status = status };
        }
        var result = await Task.Run(() => map.ValidateRoute(handle,cursor,request)).ConfigureAwait(false);
        if (token.IsCancellationRequested)
            return new(false,cursor,cursor-1,0,"Cancelled",null,frame) { Status = NavQueryStatus.Cancelled };
        return result with { SnapshotFrame = frame };
    }

    public static async Task<RouteRepair> RepairRouteAsync(RouteHandle handle,int cursor,NavQueryRequest request,
        NavQueryOptions? options = null,CancellationToken token = default)
    {
        var (map,round,frame,status) = await Snapshot(token).ConfigureAwait(false);
        if (map == null || handle.Read()?.Round != round)
            return new(RepairKind.Failed,new(map == null ? status : NavQueryStatus.RoundEnded,round,frame,0)
                { RequestId = request.RequestId },0);
        var repair = await Task.Run(() => map.RepairRoute(handle,cursor,request,options,token)).ConfigureAwait(false);
        repair.Result.Route?.AssignRound(round);
        return repair with { Result = repair.Result with { RoundId = round, SubmitFrame = frame, SnapshotFrame = frame } };
    }

    public static async Task<RouteEstimate[]> EstimateRoutesAsync(IReadOnlyList<NavQueryRequest> requests,
        NavQueryOptions? options = null,CancellationToken token = default)
    {
        var input = requests.ToArray();
        if (input.Length == 0) return [];
        var (map,round,frame,status) = await Snapshot(token).ConfigureAwait(false);
        if (map == null)
            return Array.ConvertAll(input, _ => new RouteEstimate(Reachability.Unknown,float.PositiveInfinity,
                float.PositiveInfinity,0,default,null,true,0,status,round,0));
        return await Task.Run(() => Array.ConvertAll(input,r => map.Estimate(r,options,token) with
            { RoundId = round, SnapshotFrame = frame })).ConfigureAwait(false);
    }
}

internal readonly record struct SnapshotResult(QuerySnapshot? Map,long Round,long Frame,NavQueryStatus Status);

internal sealed partial class QueryPool
{
    private static long nextPool;
    internal readonly long Identity = Interlocked.Increment(ref nextPool);
    private readonly HashSet<SearchHandle> searches = [];
    private long searchBytes;
    internal int SearchCount { get { lock (gate) return searches.Count; } }
    private bool published;
    internal bool Ready
    {
        get { lock (gate) return published && latest is { Invalidated:false } && !stopping.IsCancellationRequested; }
    }

    internal async Task<SnapshotResult> Snapshot(CancellationToken token)
    {
        Frame? frame;
        SnapshotResult Fail(NavQueryStatus status) => new(null,round,frame?.Number ?? 0,status);
        lock (gate)
        {
            frame = latest;
            if (token.IsCancellationRequested) return Fail(NavQueryStatus.Cancelled);
            if (stopping.IsCancellationRequested) return Fail(NavQueryStatus.RoundEnded);
            if (frame == null || frame.Invalidated) return Fail(NavQueryStatus.NotReady);
        }
        QuerySnapshot? map;
        try { map = await frame.Ready.Task.WaitAsync(token).ConfigureAwait(false); }
        catch (OperationCanceledException) { return Fail(NavQueryStatus.Cancelled); }
        if (stopping.IsCancellationRequested) return Fail(NavQueryStatus.RoundEnded);
        // Once admitted, retain the submission frame just as ordinary queries do.
        if (map == null) return Fail(frame.Failure);
        return new(map,round,frame.Number,NavQueryStatus.Success);
    }

    private void Expire(long frame)
    {
        SearchHandle[] expired;
        lock (gate)
        {
            if (searches.Count == 0) return;
            var limits = Settings.Searches ?? new();
            expired = searches.Where(h => frame-h.Created >= limits.LifetimeFrames ||
                frame-h.LastUsed >= limits.IdleFrames).ToArray();
        }
        foreach (var handle in expired)
            handle.End(stopping.IsCancellationRequested ? NavQueryStatus.RoundEnded : NavQueryStatus.Expired);
    }

    internal async Task<SearchProgress> StartSearch(NavQueryRequest request,int slice,NavQueryOptions options,CancellationToken token)
    {
        Frame? frame;
        SearchProgress Fail(NavQueryStatus status) => new(new(status,round,frame?.Number ?? 0,0) { RequestId = request.RequestId },null);
        lock (gate)
        {
            frame = latest;
            if (token.IsCancellationRequested) return Fail(NavQueryStatus.Cancelled);
            if (frame == null || frame.Invalidated) return Fail(NavQueryStatus.NotReady);
            if (slice <= 0 || options.MaxExpansions < 0 || options.Timeout < TimeSpan.Zero)
                return Fail(NavQueryStatus.InvalidInput);
            if (stopping.IsCancellationRequested) return Fail(NavQueryStatus.RoundEnded);
            if (frame.References == 0 && retained >= Settings.MaxRetainedFrames) return Fail(NavQueryStatus.QueueFull);
            if (frame.References++ == 0) retained++;
        }
        SearchHandle? handle = null;
        var limits = Settings.Searches ?? new();
        try
        {
            var snapshot = await frame.Ready.Task.WaitAsync(token).ConfigureAwait(false);
            if (snapshot == null) return Fail(frame.Failure);
            lock (gate)
            {
                if (stopping.IsCancellationRequested) return Fail(NavQueryStatus.RoundEnded);
                if (searches.Count >= limits.Count || searchBytes+8192 > limits.Bytes) return Fail(NavQueryStatus.ResourceLimit);
                handle = new(snapshot,request,options,round,frame.Number,Identity,Release) { Reserve = Resize };
                searches.Add(handle);
                searchBytes += handle.Reserved;
            }
            handle.Observe(token);
            return await handle.Advance(slice,frame.Number,token).ConfigureAwait(false);
        }
        catch (OperationCanceledException) { return Fail(NavQueryStatus.Cancelled); }
        finally
        {
            if (handle == null) lock (gate) { if (--frame.References == 0) retained--; }
        }
        bool Resize(SearchHandle search,long bytes)
        {
            lock (gate)
            {
                if (searchBytes+bytes-search.Reserved > limits.Bytes) return false;
                searchBytes += bytes-search.Reserved;
                search.Reserved = bytes;
                return true;
            }
        }
        void Release(SearchHandle search)
        {
            lock (gate)
            {
                if (!searches.Remove(search)) return;
                searchBytes -= search.Reserved;
                if (--frame.References == 0) retained--;
            }
        }
    }
}
