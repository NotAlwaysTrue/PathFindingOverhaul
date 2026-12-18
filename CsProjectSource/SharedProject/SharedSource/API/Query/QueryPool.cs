using System.Diagnostics;

namespace PathFindingOverhaul;

internal sealed partial class QueryPool
{
    internal readonly NavQuerySettings Settings;
    private readonly long round;
    private QueryCapture? capture = new();
    private readonly object gate = new();
    private readonly CancellationTokenSource stopping = new();
    private readonly SemaphoreSlim slots;
    private readonly Thread[] workers;
    private readonly Queue<Lane> small = new(), characters = new(), vessels = new();
    private int turn, active, retained;
    private bool collecting;
    private Frame? latest;
    private readonly long started = Stopwatch.GetTimestamp();
    private long completed, elapsed, allocated, failures;

    private sealed class Frame(long number)
    {
        internal readonly long Number = number;
        internal readonly TaskCompletionSource<QuerySnapshot?> Ready = new(TaskCreationOptions.RunContinuationsAsynchronously);
        internal int References;
        internal bool Invalidated;
        internal double Milliseconds;
        internal long Bytes;
        internal NavQueryStatus Failure = NavQueryStatus.NotReady;
    }

    private sealed class Batch(NavQueryRequest[] input, NavQueryOptions options, CancellationToken token,
        QuerySnapshot snapshot, long frame, long start)
    {
        internal readonly NavQueryRequest[] Input = input;
        internal readonly NavQueryOptions Options = options;
        internal readonly CancellationToken Token = token;
        internal readonly QuerySnapshot Snapshot = snapshot;
        internal readonly long Frame = frame, Start = start;
        internal readonly NavQueryResult[] Output = new NavQueryResult[input.Length];
        internal readonly TaskCompletionSource Done = new(TaskCreationOptions.RunContinuationsAsynchronously);
        internal int Remaining = input.Length;
        internal bool Started;
    }

    private sealed class Lane(Batch batch, bool vessel)
    {
        internal readonly Batch Batch = batch;
        internal readonly bool Vessel = vessel;
        internal readonly List<int> Indices = [];
        internal int Next;
    }

    internal QueryPool(NavQuerySettings settings, long roundId)
    {
        Settings = settings;
        round = roundId;
        if (settings.Workers is < 0 or > 1024 || settings.QueueCapacity < 1 ||
            settings.Searches is { Count: < 1 } or { Bytes: < 1 } or { IdleFrames: < 1 } or { LifetimeFrames: < 1 } ||
            settings.MaxRetainedFrames < 1 || settings.ChunkSize < 1)
        { throw new ArgumentOutOfRangeException(nameof(settings)); }
        slots = new(settings.QueueCapacity);
        workers = new Thread[settings.Workers == 0 ? Math.Max(1, Environment.ProcessorCount - 2) : settings.Workers];
        for (int i = 0; i < workers.Length; i++)
        {
            workers[i] = new Thread(Work) { IsBackground = true, Name = $"PFO query {i}" };
            workers[i].Start();
        }
    }

    internal NavQueryStatistics Statistics
    {
        get
        {
            lock (gate)
            {
                long count = Interlocked.Read(ref completed);
                return new(workers.Length, Settings.QueueCapacity - slots.CurrentCount, active, retained,
                    count, count / Math.Max(1e-6, Stopwatch.GetElapsedTime(started).TotalSeconds),
                    Interlocked.Read(ref elapsed) * 1000d / Stopwatch.Frequency / Math.Max(1, count),
                    latest?.Milliseconds ?? 0, latest?.Bytes ?? 0, Interlocked.Read(ref allocated), failures);
            }
        }
    }

    internal void Begin(long number)
    {
        Expire(number);
        lock (gate)
        {
            if (stopping.IsCancellationRequested) { return; }
            if (collecting) { latest!.Ready.TrySetResult(null); }
            latest = new(number);
            collecting = true;
        }
    }

    // A port can lock between GameScreen updates. New submissions must not
    // use the old vessel poses. Existing batches still own their original frame.
    internal void InvalidatePublishedFrame()
    {
        lock (gate)
        {
            if (!collecting && latest != null) { latest.Invalidated = true; }
        }
    }

    internal void Publish(QuerySnapshot? supplied = null)
    {
        Frame frame;
        lock (gate)
        {
            if (!collecting) { return; }
            frame = latest!;
        }
        long start = Stopwatch.GetTimestamp();
        QuerySnapshot? snapshot = null;
        try { snapshot = supplied ?? Volatile.Read(ref capture)?.Read(); }
        catch (Exception ex)
        {
            frame.Failure = NavQueryStatus.InternalError;
            Interlocked.Increment(ref failures);
            Trace.TraceError($"PFO snapshot failed: {ex}");
        }
        lock (gate)
        {
            frame.Milliseconds = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
            frame.Bytes = snapshot?.Bytes ?? 0;
            if (snapshot != null) Ready = true;
            if (latest == frame) { collecting = false; }
            frame.Ready.TrySetResult(snapshot);
        }
    }

    internal async Task<NavQueryResult[]> Submit(IReadOnlyList<NavQueryRequest> requests, NavQueryOptions options,
        CancellationToken token, bool owned = false)
    {
        long start = Stopwatch.GetTimestamp();
        int count = requests.Count;
        Frame? frame;
        NavQueryResult[] Fail(NavQueryStatus status) =>
            Enumerable.Range(0,count).Select(i => new NavQueryResult(status,round,frame?.Number ?? 0,0)
                { RequestId = requests[i].RequestId }).ToArray();
        lock (gate)
        {
            frame = latest;
            if (stopping.IsCancellationRequested) { return Fail(NavQueryStatus.RoundEnded); }
            if (token.IsCancellationRequested) { return Fail(NavQueryStatus.Cancelled); }
            if (!Enum.IsDefined(options.Mode) || options.MaxExpansions < 0 || options.Timeout < TimeSpan.Zero ||
                options.Timeout.TotalMilliseconds > int.MaxValue) { return Fail(NavQueryStatus.InvalidInput); }
            if (frame == null || frame.Invalidated) { return Fail(NavQueryStatus.NotReady); }
            // Waiting for a different snapshot would change the meaning of this request.
            if (frame.References == 0 && retained >= Settings.MaxRetainedFrames) { return Fail(NavQueryStatus.QueueFull); }
            if (frame.References++ == 0) { retained++; }
        }
        bool acquired = false;
        using var linked = CancellationTokenSource.CreateLinkedTokenSource(token, stopping.Token);
        if (options.Timeout > TimeSpan.Zero) { linked.CancelAfter(options.Timeout); }
        try
        {
            var input = owned ? (NavQueryRequest[])requests : requests.ToArray();
            if (options.Mode == NavQueryMode.LowLatency)
            {
                if (!slots.Wait(0)) { return Fail(NavQueryStatus.QueueFull); }
            }
            else { await slots.WaitAsync(linked.Token).ConfigureAwait(false); }
            acquired = true;
            var snapshot = await frame.Ready.Task.WaitAsync(linked.Token).ConfigureAwait(false);
            if (snapshot == null) { return Fail(stopping.IsCancellationRequested ? NavQueryStatus.RoundEnded : frame.Failure); }
            var batch = new Batch(input, options, token, snapshot, frame.Number, start);
            Lane? crew = null, ship = null;
            for (int i = 0; i < input.Length; i++)
            {
                var lane = input[i].Profile.Type == NavQueryType.Vessel
                    ? ship ??= new(batch,true) : crew ??= new(batch,false);
                lane.Indices.Add(i);
            }
            lock (gate)
            {
                if (stopping.IsCancellationRequested) { return Fail(NavQueryStatus.RoundEnded); }
                if (crew != null) { (input.Length == 1 ? small : characters).Enqueue(crew); }
                if (ship != null) { vessels.Enqueue(ship); }
                Monitor.PulseAll(gate);
            }
            if (options.Timeout != default || token.CanBeCanceled)
            {
                using var registration = linked.Token.Register(() =>
                {
                    lock (gate)
                    {
                        if (batch.Started || batch.Done.Task.IsCompleted) return;
                        Remove(small); Remove(characters); Remove(vessels);
                        var status = stopping.IsCancellationRequested ? NavQueryStatus.RoundEnded :
                            token.IsCancellationRequested ? NavQueryStatus.Cancelled : NavQueryStatus.QueueTimeout;
                        for (int i = 0; i < batch.Input.Length; i++)
                            batch.Output[i] = new(status,round,batch.Frame,0) { RequestId = batch.Input[i].RequestId };
                        batch.Done.TrySetResult();
                    }
                    void Remove(Queue<Lane> queue)
                    {
                        for (int n = queue.Count; n > 0; n--)
                        {
                            var lane = queue.Dequeue();
                            if (lane.Batch != batch) queue.Enqueue(lane);
                        }
                    }
                });
                await batch.Done.Task.ConfigureAwait(false);
            }
            else await batch.Done.Task.ConfigureAwait(false);
            return batch.Output;
        }
        catch (OperationCanceledException)
        {
            return Fail(stopping.IsCancellationRequested ? NavQueryStatus.RoundEnded :
                token.IsCancellationRequested ? NavQueryStatus.Cancelled : NavQueryStatus.QueueTimeout);
        }
        finally
        {
            if (acquired) { slots.Release(); }
            lock (gate) { if (--frame.References == 0) { retained--; } }
        }
    }

    private void Work()
    {
        var kernel = new QueryKernel();
        while (true)
        {
            Lane lane;
            int first, end;
            lock (gate)
            {
                while (small.Count + characters.Count + vessels.Count == 0)
                {
                    if (stopping.IsCancellationRequested) { return; }
                    Monitor.Wait(gate);
                }
                var queue = (turn++ & 3) switch
                {
                    0 when vessels.Count > 0 => vessels,
                    1 when characters.Count > 0 => characters,
                    _ => small.Count > 0 ? small : characters.Count > 0 ? characters : vessels
                };
                lane = queue.Dequeue();
                lane.Batch.Started = true;
                first = lane.Next;
                int chunk = lane.Vessel || lane.Batch.Options.Mode == NavQueryMode.LowLatency ? 1 : Settings.ChunkSize;
                end = lane.Next += Math.Min(lane.Indices.Count - first, chunk);
                if (end < lane.Indices.Count) { queue.Enqueue(lane); }
                active++;
            }
            var batch = lane.Batch;
            kernel.BeginChunk();
            long before = GC.GetAllocatedBytesForCurrentThread();
            long latency = 0;
            for (int j = first; j < end; j++)
            {
                int i = lane.Indices[j];
                if (stopping.IsCancellationRequested || batch.Token.IsCancellationRequested)
                {
                    batch.Output[i] = new(stopping.IsCancellationRequested ? NavQueryStatus.RoundEnded : NavQueryStatus.Cancelled,
                        round,batch.Frame,batch.Frame) { RequestId = batch.Input[i].RequestId };
                    continue;
                }
                try
                {
                    batch.Output[i] = kernel.Run(batch.Snapshot, batch.Input[i], batch.Options, batch.Start,
                        batch.Token, stopping.Token, round, batch.Frame);
                }
                catch (Exception ex)
                {
                    Trace.TraceError($"PFO query failed: {ex}");
                    batch.Output[i] = new(NavQueryStatus.InternalError, round, batch.Frame, batch.Frame) { RequestId = batch.Input[i].RequestId };
                }
                latency += Stopwatch.GetTimestamp() - batch.Start;
            }
            kernel.EndChunk();
            Interlocked.Add(ref allocated, GC.GetAllocatedBytesForCurrentThread() - before);
            Interlocked.Add(ref elapsed, latency);
            Interlocked.Add(ref completed, end - first);
            lock (gate) { active--; }
            if (Interlocked.Add(ref batch.Remaining, first - end) == 0) { batch.Done.TrySetResult(); }
        }
    }

    internal void Stop()
    {
        stopping.Cancel();
        Expire(long.MaxValue);
        Interlocked.Exchange(ref capture,null);
        lock (gate)
        {
            latest?.Ready.TrySetResult(null);
            latest = null;
            Monitor.PulseAll(gate);
        }
        foreach (var thread in workers) { thread.Join(); }
    }
}
