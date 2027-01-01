using Barotrauma;

namespace PathFindingOverhaul;

internal enum DropAllowance { None, Ordinary, Forced }

// Charge once when a face's exits are built, not once per incoming label.
// Rebuilding a face for a different posture or a door retry costs another unit.
internal sealed class SearchBudget(bool character, bool localSwimProbe = false) : IDisposable
{
    // A callback may retain nodes or start a nested search. Recycle only
    // the cleared index of the first policy, never its nodes or a live map.
    private const int MaxRetainedViews = 4096;
    private static Dictionary<RoutePoint, PathNode>? idleViews;
    private Dictionary<RoutePoint, PathNode>? firstViews;
    internal Dictionary<RoutePoint, PathNode> RentViews()
    {
        if (firstViews != null) { return new(); }
        return firstViews = Interlocked.Exchange(ref idleViews, null) ?? new();
    }

    public void Dispose()
    {
        var views = firstViews;
        firstViews = null;
        // A short last pass can leave the large backing array of an earlier
        // attempt in place, even though its nodes have already been cleared.
        if (views == null || idleViews != null || views.EnsureCapacity(0) > MaxRetainedViews) { return; }
        views.Clear();
        Interlocked.CompareExchange(ref idleViews, views, null);
    }

    internal const int InitialFaceLimit = 512;
    private const int CharacterFaceLimit = 2 * InitialFaceLimit;
    internal DropAllowance AllowedDrops { get; set; }
    internal DropAllowance DeferredDrops { get; set; }

    // Retry only the least risky class actually encountered. A forced edge
    // pruned on the first pass will be seen again on the ordinary pass.
    internal bool DeferDrop(PlatformDrop drop)
    {
        var required = drop.Forced ? DropAllowance.Forced : DropAllowance.Ordinary;
        if (required <= AllowedDrops) { return false; }
        if (DeferredDrops == DropAllowance.None || required < DeferredDrops) { DeferredDrops = required; }
        return true;
    }
    // Helm and level-progress queries can span the entire ocean map.
    internal bool ReserveForCrouch { get; set; }
    internal HashSet<Hull>? FailedRooms;
    private int FaceLimit => !character ? 16384 : ReserveForCrouch ? InitialFaceLimit : CharacterFaceLimit;
    private int expanded;
    private int visits = localSwimProbe ? 128 : int.MaxValue;
    internal bool Exhausted => expanded >= FaceLimit || visits == 0;
    internal bool TryVisit()
    {
        if (visits == 0) { return false; }
        visits--;
        return true;
    }
    internal bool TryExpand()
    {
        if (expanded >= FaceLimit) { return false; }
        expanded++;
        return true;
    }
    internal string Failure => visits == 0 ? "Local swim probe reached its search limit" :
        $"Search reached the limit of {FaceLimit} triangle faces";
}
