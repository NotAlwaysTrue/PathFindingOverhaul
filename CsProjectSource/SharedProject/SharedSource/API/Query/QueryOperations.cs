using System.Numerics;

namespace PathFindingOverhaul;

public static partial class NavMeshQuery
{
    public static int ActiveSearches => Volatile.Read(ref current)?.SearchCount ?? 0;

    public static Task<SearchProgress> BeginSearchAsync(NavQueryRequest request,int expansions,
        NavQueryOptions? options = null,CancellationToken token = default) =>
        Volatile.Read(ref current)?.StartSearch(request,expansions,options ?? defaults,token)
        ?? Task.FromResult(new SearchProgress(Unavailable(token),null));

    public static Task<SearchProgress> ContinueSearchAsync(SearchHandle handle,int expansions,CancellationToken token = default)
    {
        var pool = Volatile.Read(ref current);
        if (pool == null || pool.Identity != handle.Owner)
            return Task.FromResult(new SearchProgress(new(NavQueryStatus.RoundEnded,CurrentRoundId,CurrentFrame,0),null));
        return handle.Advance(expansions,CurrentFrame,token);
    }

    public static async Task<QuerySnapshot> ExportSnapshotAsync(CancellationToken token = default) =>
        (await Snapshot(token).ConfigureAwait(false)).Map;

    private static Task<(QuerySnapshot Map,long Round,long Frame)> Snapshot(CancellationToken token) =>
        Volatile.Read(ref current)?.Snapshot(token) ??
        Task.FromException<(QuerySnapshot,long,long)>(new InvalidOperationException("No active navigation session"));

    public static async Task<RouteValidation> ValidateRouteAsync(RouteHandle handle,int cursor,
        NavQueryRequest request,CancellationToken token = default)
    {
        var (map,round,frame) = await Snapshot(token).ConfigureAwait(false);
        if (handle.Read()?.Round != round) return new(false,cursor,cursor-1,0,"Round ended",null,frame);
        var result = await Task.Run(() => map.ValidateRoute(handle,cursor,request),token).ConfigureAwait(false);
        return result with { SnapshotFrame = frame };
    }

    public static async Task<RouteRepair> RepairRouteAsync(RouteHandle handle,int cursor,NavQueryRequest request,
        NavQueryOptions? options = null,CancellationToken token = default)
    {
        var (map,round,frame) = await Snapshot(token).ConfigureAwait(false);
        if (handle.Read()?.Round != round) return new(RepairKind.Failed,new(NavQueryStatus.RoundEnded,round,frame,0),0);
        var repair = await Task.Run(() => map.RepairRoute(handle,cursor,request,options,token),token).ConfigureAwait(false);
        repair.Result.Route?.AssignRound(round);
        return repair with { Result = repair.Result with { RoundId = round, SubmitFrame = frame, SnapshotFrame = frame } };
    }

    public static async Task<RouteEstimate[]> EstimateRoutesAsync(IReadOnlyList<NavQueryRequest> requests,
        NavQueryOptions? options = null,CancellationToken token = default)
    {
        var input = requests.ToArray();
        var (map,round,frame) = await Snapshot(token).ConfigureAwait(false);
        return await Task.Run(() => Array.ConvertAll(input,r => map.Estimate(r,options,token) with
            { RoundId = round, SnapshotFrame = frame }),token).ConfigureAwait(false);
    }
}

internal sealed partial class QueryPool
{
    private static long nextPool;
    internal readonly long Identity = Interlocked.Increment(ref nextPool);
    private readonly HashSet<SearchHandle> searches = [];
    private long searchBytes;
    internal int SearchCount { get { lock (gate) return searches.Count; } }
    internal bool Ready { get; private set; }

    internal async Task<(QuerySnapshot Map,long Round,long Frame)> Snapshot(CancellationToken token)
    {
        Frame frame;
        lock (gate)
        {
            if (stopping.IsCancellationRequested || latest is not { Invalidated:false } f)
                throw new InvalidOperationException("No current snapshot");
            frame = f;
        }
        var map = await frame.Ready.Task.WaitAsync(token).ConfigureAwait(false);
        if (map == null || frame.Invalidated || stopping.IsCancellationRequested)
            throw new InvalidOperationException("Snapshot no longer available");
        return (map,round,frame.Number);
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
        SearchProgress Fail(NavQueryStatus status) => new(new(status,round,frame?.Number ?? 0,0),null);
        lock (gate)
        {
            frame = latest;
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
