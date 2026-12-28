using System.Diagnostics;

namespace PathFindingOverhaul;

public sealed record SearchLimits(int Count = 64, long Bytes = 64L << 20, int IdleFrames = 120, int LifetimeFrames = 600);
public sealed record SearchProgress(NavQueryResult Result, SearchHandle? Search);

/// <summary>A suspended solver owns only values, its snapshot and its async continuations. No worker waits between slices.</summary>
public sealed class SearchHandle : IDisposable
{
    private readonly object sync = new();
    private readonly CancellationTokenSource stop = new();
    private readonly long round, frame, requestId;
    private QueryKernel? kernel;
    private Func<ValueTask<NavQueryResult>>? start;
    private TaskCompletionSource? resume;
    private TaskCompletionSource<SearchProgress>? output;
    private int budget;
    private bool busy;
    private NavQueryStatus? terminal;
    private Action<SearchHandle>? release;
    private CancellationTokenRegistration cancellation;
    public long RequestId => requestId;
    internal long Created => frame;
    internal long LastUsed { get; private set; }
    internal long Reserved { get; set; } = 8192;
    internal Func<SearchHandle,long,bool>? Reserve;
    internal long Owner { get; }
    public long Id { get; } = Interlocked.Increment(ref nextId);
    private static long nextId;

    internal SearchHandle(QuerySnapshot map, NavQueryRequest input, NavQueryOptions limits,long round,long frame,
        long owner = 0,Action<SearchHandle>? release = null)
    {
        this.round = round;
        LastUsed = this.frame = frame;
        requestId = input.RequestId;
        Owner = owner;
        this.release = release;
        var solver = kernel = new() { Slices = this };
        start = () => solver.Solve(map,input,limits,Stopwatch.GetTimestamp(),stop.Token,default,round,frame);
    }

    internal void Observe(CancellationToken token)
    {
        var registration = token.Register(static s => ((SearchHandle)s!).Dispose(),this);
        lock (sync)
        {
            if (terminal != null) registration.Unregister();
            else cancellation = registration;
        }
    }
    private NavQueryResult Result(NavQueryStatus status) =>
        new(status,round,frame,frame) { Expansions = kernel?.Expanded ?? 0, RequestId = requestId };

    public Task<SearchProgress> ContinueSearchAsync(int expansions,CancellationToken token = default)
        => Advance(expansions,LastUsed,token);

    internal async Task<SearchProgress> Advance(int expansions,long now,CancellationToken token)
    {
        Task<SearchProgress> task;
        lock (sync)
        {
            if (terminal != null) return new(Result(terminal.Value),null);
            if (busy) return new(Result(NavQueryStatus.Busy),null);
            if (expansions <= 0) return new(Result(NavQueryStatus.InvalidInput),this);
            busy = true;
            LastUsed = now;
            budget = expansions;
            output = new(TaskCreationOptions.RunContinuationsAsynchronously);
            task = output.Task;
            if (resume != null) { resume.TrySetResult(); resume = null; }
            else if (start is { } run)
            {
                start = null;
                _ = Task.Run(async () =>
                {
                    try { Finish(await run().ConfigureAwait(false)); }
                    catch (Exception) { Finish(Result(NavQueryStatus.InternalError)); }
                });
            }
        }
        using var registration = token.Register(static state => ((SearchHandle)state!).Dispose(),this);
        var progress = await task.ConfigureAwait(false);
        lock (sync)
        {
            busy = false;
            if (terminal != null && progress.Search != null) return new(Result(terminal.Value),null);
            return progress;
        }
    }

    internal bool Pause(int expanded,out ValueTask pending)
    {
        pending = default;
        if (budget-- > 0) return false;
        if (Reserve != null && !Reserve(this,kernel!.StateBytes)) End(NavQueryStatus.ResourceLimit);
        lock (sync)
        {
            if (terminal != null) { stop.Token.ThrowIfCancellationRequested(); return false; }
            resume = new(TaskCreationOptions.RunContinuationsAsynchronously);
            pending = Wait(resume.Task);
            output!.TrySetResult(new(Result(NavQueryStatus.InProgress),this));
            return true;
        }
        async ValueTask Wait(Task signal)
        {
            await signal.ConfigureAwait(false);
            budget--;
            kernel!.ResumeExpansion();
        }
    }

    private void Finish(NavQueryResult result)
    {
        Action<SearchHandle>? callback;
        lock (sync)
        {
            if (terminal != null) result = Result(terminal.Value);
            terminal ??= NavQueryStatus.Expired;
            callback = release;
            release = null;
            Reserve = null;
            start = null;
            kernel = null;
            resume = null;
            cancellation.Unregister();
        }
        callback?.Invoke(this);
        output?.TrySetResult(new(result,null));
        output = null;
    }

    internal void End(NavQueryStatus status)
    {
        bool unused;
        Action<SearchHandle>? callback = null;
        lock (sync)
        {
            if (terminal != null) return;
            terminal = status;
            stop.Cancel();
            unused = start != null;
            if (resume != null)
            {
                // The parked continuation can only unwind after cancellation.
                // Return its pool reservation before Dispose returns.
                callback = release;
                release = null;
                Reserve = null;
                resume.TrySetResult();
            }
        }
        callback?.Invoke(this);
        if (unused) Finish(Result(status));
    }
    public void Dispose() => End(NavQueryStatus.Cancelled);
}

public sealed partial class QuerySnapshot
{
    public Task<SearchProgress> BeginSearchAsync(NavQueryRequest input,int expansions,NavQueryOptions? options = null,
        CancellationToken token = default)
    {
        var handle = new SearchHandle(this,input,options ?? new(),0,Version);
        handle.Observe(token);
        return handle.Advance(expansions,Version,token);
    }
}
