using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class NavigationWorld
{
    // Room-local anchors, outside the baked face graph. Water must never join
    // islands permanently or change the origin flood or docking permissions.
    private readonly Dictionary<Face,List<(Face To, Portal Span)>> swimAnchors = new();

    private void PrepareSwimAnchors(Region room)
    {
        foreach (var (from, drops) in room.Drops)
        {
            foreach (var (to, start, end, _) in drops)
            {
                // A Hull boundary needs its own checked gap or seam crossing.
                if (to.Region != room) { continue; }
                Add(from,to,start,end);
                Add(to,from,end,start);
            }
        }

        void Add(Face from, Face to, Vector2 a, Vector2 b)
        {
            if (!swimAnchors.TryGetValue(from,out var anchors)) { swimAnchors[from] = anchors = []; }
            anchors.Add((to,new(a,b)));
        }
    }

    internal static bool CanSwimAcross(Region room, Portal span, AgentShape shape)
    {
        if (room.Obsolete || room.Key.Hull is not { WaterVolume: > 0 } hull) { return false; }
        var a = room.ToWorld(span.A);
        var b = room.ToWorld(span.B);
        return Math.Max(a.Y,b.Y) < hull.WorldSurface &&
            !room.Blocked(a,b,shape,NavAction.Swim);
    }

    // Called only by the query, never by the baker. Both directions must pass
    // the usual destination, agent, callback and cost checks in the search.
    internal void AddSwimCrossings(Face from, AgentShape shape, List<Crossing> results)
    {
        if (!frozen || !shape.Character || from.Region.Key.Hull is not { WaterVolume: > 0 } ||
            !swimAnchors.TryGetValue(from,out var anchors)) { return; }
        var room = from.Region;
        foreach (var (to,span) in anchors)
        {
            if (!to.Allows(shape) || !CanSwimAcross(room,span,shape)) { continue; }
            var at = room.ToWorld(span.A);
            results.Add(new(to,new(at,at),room.ToWorld(span.B),Action:true,RequiresWater:true));
        }
    }
}
