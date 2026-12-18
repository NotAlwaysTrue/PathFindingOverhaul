using System.Numerics;

namespace PathFindingOverhaul;

internal sealed partial class QueryKernel
{
    // Moving hulls can split a single baked sea triangle. Generate extra
    // waypoints only for the convex outlines actually blocking the route.
    private readonly List<Vector2> corners = [];
    private readonly HashSet<QSolid> considered = [];
    private readonly List<(float Cost,int Parent)> distances = [];
    private readonly PriorityQueue<int,(float,int)> ocean = new();

    private async ValueTask<bool> SeaRoute(Location from,Location to)
    {
        var source = world.Face(from.Face);
        var box = Box(from.Mode);
        corners.Clear();
        considered.Clear();
        distances.Clear();
        ocean.Clear();
        corners.Add(from.Point);
        distances.Add((0,-1));
        ocean.Enqueue(0,(0,0));
        // Fall back to the baked corridor for long, complex terrain.
        while (ocean.TryDequeue(out int index,out var priority) && considered.Count < 32)
        {
            await Expand().ConfigureAwait(false);
            var origin = corners[index];
            float cost = distances[index].Cost;
            if (index > 0 && priority.Item1 > cost+Vector2.Distance(origin,to.Point)) { continue; }
            if (!Hit(source,origin,to.Point,box,out var blocker,out var pose))
            {
                reverse.Clear();
                for (int i = index; i > 0; i = distances[i].Parent) { reverse.Add(i); }
                for (int i = reverse.Count-1; i >= 0; i--)
                {
                    var p = corners[reverse[i]];
                    if (!Project(p,0.1f,out var loc) || !world.Face(loc.Face).Sea) { return false; }
                    steps.Add(new(loc with { Point = p },from.Mode));
                }
                foreach (var step in steps) { Append(step); }
                Append(new(to,to.Mode));
                return true;
            }
            if (blocker == null) { continue; }
            AddCorners(blocker,pose);
            int limit = corners.Count;
            for (int j = 1; j < limit; j++)
            {
                var p = corners[j];
                float next = cost+Vector2.Distance(p,origin);
                if (next >= distances[j].Cost) { continue; }
                if (Hit(source,origin,p,box,out var wall,out var transform))
                {
                    if (wall != null && considered.Count < 32) { AddCorners(wall,transform); limit = corners.Count; }
                    continue;
                }
                distances[j] = (next,index);
                ocean.Enqueue(j,(next+Vector2.Distance(p,to.Point),j));
            }
        }
        return false;

        void AddCorners(QSolid solid,QPose transform)
        {
            if (!considered.Add(solid)) { return; }
            var lo = new Vector2(float.PositiveInfinity);
            var hi = new Vector2(float.NegativeInfinity);
            foreach (var p in solid.Points)
            {
                var v = transform.World(p);
                lo = Vector2.Min(lo,v);
                hi = Vector2.Max(hi,v);
            }
            lo -= box.High+new Vector2(0.05f);
            hi -= box.Low-new Vector2(0.05f);
            Add(lo);
            Add(hi);
            Add(new(lo.X,hi.Y));
            Add(new(hi.X,lo.Y));
        }
        void Add(Vector2 p)
        {
            corners.Add(p);
            distances.Add((float.PositiveInfinity,-1));
        }
    }
}