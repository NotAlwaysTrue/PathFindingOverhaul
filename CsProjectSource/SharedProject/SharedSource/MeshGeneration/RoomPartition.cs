using Barotrauma;
using Clipper2Lib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// Split overlapping hulls before triangulation. Each cell is assigned once in
// submarine coordinates, independently of mesh bake order and actor height.
internal sealed class RoomPartition
{
    internal readonly List<(Rectangle Bounds,Hull Owner)> Cells = [];

    internal static RoomPartition? Build(Hull room, Hull[] neighbors)
    {
        var r = room.Rect;
        List<Hull>? rooms = null;
        foreach (var other in neighbors)
        {
            var b = other.Rect;
            if (b.Left >= r.Right || b.Right <= r.Left || b.Y <= r.Y-r.Height || b.Y-b.Height >= r.Y) { continue; }
            (rooms ??= [room]).Add(other);
        }
        if (rooms == null) { return null; }

        // Keep contained rooms. Exact duplicates use a single stable owner.
        rooms.Sort((a,b) =>
        {
            int area = ((long)a.Rect.Width*a.Rect.Height).CompareTo((long)b.Rect.Width*b.Rect.Height);
            return area != 0 ? area : a.ID.CompareTo(b.ID);
        });
        var xs = new SortedSet<int> { r.Left,r.Right };
        var ys = new SortedSet<int> { r.Y-r.Height,r.Y };
        var planes = new List<(Hull Low,Hull High,bool X,int At)>();
        foreach (var h in rooms)
        {
            var b = h.Rect;
            xs.Add(Math.Max(r.Left,b.Left)); xs.Add(Math.Min(r.Right,b.Right));
            ys.Add(Math.Max(r.Y-r.Height,b.Y-b.Height)); ys.Add(Math.Min(r.Y,b.Y));
            // Keep the door on the shared edge even for deep overlaps.
            foreach (var gap in h.ConnectedGaps)
            {
                if (!gap.IsRoomToRoom || gap.Removed || gap.ConnectedWall != null) { continue; }
                var peer = gap.linkedTo.OfType<Hull>().FirstOrDefault(o => o != h);
                if (peer == null || h.ID >= peer.ID || !rooms.Contains(peer)) { continue; }
                bool x = gap.IsHorizontal;
                int at = x ? gap.Rect.Center.X : gap.Rect.Y-gap.Rect.Height/2;
                int a1 = x ? b.Center.X : b.Y-b.Height/2;
                int a2 = x ? peer.Rect.Center.X : peer.Rect.Y-peer.Rect.Height/2;
                if (a1 == a2) { continue; }
                if (x && at > r.Left && at < r.Right) { xs.Add(at); }
                if (!x && at > r.Y-r.Height && at < r.Y) { ys.Add(at); }
                planes.Add(a1 < a2 ? (h,peer,x,at) : (peer,h,x,at));
            }
        }
        var result = new RoomPartition();
        var xCuts = xs.ToArray();
        var yCuts = ys.ToArray();
        for (int j = 1; j < yCuts.Length; j++)
        for (int i = 1; i < xCuts.Length; i++)
        {
            int left = xCuts[i-1], bottom = yCuts[j-1];
            bool Covers(Hull h) => h.Rect.Left <= left && left < h.Rect.Right &&
                h.Rect.Y-h.Rect.Height <= bottom && bottom < h.Rect.Y;
            Hull? owner = null;
            int best = int.MaxValue;
            foreach (var candidate in rooms)
            {
                if (!Covers(candidate)) { continue; }
                int conflicts = 0;
                foreach (var (low,high,x,at) in planes)
                {
                    if (candidate == ((x ? left : bottom) < at ? high : low) && Covers(low) && Covers(high))
                    { conflicts++; }
                }
                if (conflicts >= best) { continue; }
                owner = candidate;
                best = conflicts;
                if (best == 0) { break; }
            }
            result.Cells.Add((new(left,yCuts[j],xCuts[i]-left,yCuts[j]-bottom),owner!));
        }
        return result;
    }

    internal Paths64 Domain(Hull room)
    {
        var paths = new Paths64();
        foreach (var (r,owner) in Cells)
        {
            if (owner == room) { paths.Add(MeshMath.Box(r.Left,r.Y-r.Height,r.Right,r.Y)); }
        }
        return paths.Count > 1 ? Clipper.Union(paths,FillRule.NonZero) : paths;
    }

    internal Hull At(Hull hint, Vector2 local)
    {
        Hull? found = null;
        foreach (var (r,owner) in Cells)
        {
            if (local.X < r.Left || local.X > r.Right || local.Y < r.Y-r.Height || local.Y > r.Y) { continue; }
            if (owner == hint) { return hint; }
            found ??= owner;
        }
        return found ?? hint;
    }
}

internal sealed partial class NavigationWorld
{
    private readonly Dictionary<Hull,RoomPartition?> partitions = [];

    internal RoomPartition? Partition(Hull room)
    {
        if (!partitions.TryGetValue(room,out var result))
        { partitions[room] = result = RoomPartition.Build(room,AdjacentRooms(room)); }
        return result;
    }

    internal Hull RoomAt(Hull hint, Vector2 world) =>
        Partition(hint)?.At(hint,world-(hint.Submarine?.Position ?? Vector2.Zero)) ?? hint;

}
