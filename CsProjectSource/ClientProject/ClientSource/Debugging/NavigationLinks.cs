using Barotrauma;
using Microsoft.Xna.Framework;
using Microsoft.Xna.Framework.Graphics;

namespace PathFindingOverhaul;

internal sealed partial class MeshPreview
{
    private readonly record struct VerticalMarker(Portal Segment, Entity Equipment, VerticalDirection Direction);
    private readonly record struct Connection(Region From, Region To, Vector2 Start, Vector2 Via,
        Vector2 Landing, Vector2 End, Gap Gap, Gap? ArrivalGap, AgentShape Shape);
    private readonly Dictionary<Gap, bool> drawnGaps = [];
    internal static bool TryGetLink(Gap gap, out bool crouch) => primary.drawnGaps.TryGetValue(gap, out crouch);

    private static void CollectConnections(FaceIsland island, AgentShape shape,
        HashSet<FaceIsland>? editorIslands, Dictionary<Gap, Connection> links)
    {
        var spans = new List<Portal>();
        foreach (var face in island.Faces)
        {
            var region = face.Region;
            var center = region.ToWorld(face.Center);
            foreach (var exit in NavigationWorld.Instance.Crossings(face, shape, shape.Right - shape.Left, center, center))
            {
                if ((exit.Gap ?? exit.ArrivalGap) is not Gap gap || exit.To.Region.Obsolete ||
                    !exit.To.Allows(shape) || links.TryGetValue(gap, out var prior) && (!prior.Shape.Crouches || shape.Crouches) ||
                    gap.ConnectedWall == null && !VisibleForPreview(exit.To, shape, editorIslands)) { continue; }
                var other = exit.To.Region;
                var via = exit.Via;
                var landing = exit.Landing;
                // The search clips broad seams after enumerating crossings. Door and
                // docking actions already carry their validated instantaneous points.
                if (!exit.Action && exit.Edge.A != exit.Edge.B)
                {
                    region.ClearParts(exit.Edge, shape, face.Mode, spans, exit.To);
                    if (spans.Count == 0) { continue; }
                    via = landing = spans.MaxBy(p => Vector2.DistanceSquared(p.A, p.B)).Middle;
                }
                else if (!exit.Action && !NavigationWorld.Instance.Frozen && gap.IsRoomToRoom &&
                    (region.Blocked(via, landing, shape, face.Mode) || other.Blocked(via, landing, shape, exit.To.Mode)))
                {
                    // Editor fallback anchors are projections on the point mesh.
                    // Check them just like the baked runtime anchors.
                    continue;
                }
                var entry = region.ToLocal(via);
                var arrival = other.ToLocal(landing);
                links[gap] = new(region, other, Inset(face, entry), entry, arrival, Inset(exit.To, arrival),
                    gap, exit.ArrivalGap, shape);
            }
        }

        // A flush doorway can have identical entry and landing points.
        static Vector2 Inset(Face face, Vector2 point)
        {
            var edge = face.Closest(point);
            var delta = face.Center - edge;
            return edge + delta * Math.Min(1, 32 / Math.Max(1, delta.Length()));
        }
    }

    private static IEnumerable<VerticalMarker> CollectVerticalMarkers(Region region, List<FaceIsland> islands, AgentShape shape)
    {
        if (islands.Count == 0 || region.Key.Hull is not Hull hull) { yield break; }
        var world = NavigationWorld.Instance;
        world.PreparePlatformDrops(region);
        foreach (var source in region.Drops.Keys)
        {
            if (!islands.Contains(source.Island)) { continue; }
            foreach (var drop in world.PlatformExits(source, shape))
            {
                if (drop.To.Region == region ? !islands.Contains(drop.To.Island) : !world.Reachable(drop.To,shape)) { continue; }
                yield return new(new(region.ToLocal(drop.Via), region.ToLocal(drop.Landing)),
                    drop.Drop!.Value.Surface, VerticalDirection.Drop | VerticalDirection.OneWay);
            }
        }
        // A continuous vertical walk area needs no equipment or extra graph edge.
        // Intersect the walk triangles at the center of each tall strip.
        foreach (var island in islands)
        {
            var walk = island.Faces.Where(f => f.Mode == NavAction.Walk).ToArray();
            var columns = walk.Where(f => f.Vertices.Max(v => v.Y) - f.Vertices.Min(v => v.Y) > 48)
                .Select(f => (f.Vertices.Min(v => v.X) + f.Vertices.Max(v => v.X)) / 2).Distinct();
            foreach (float x in columns)
            {
                var top = new Vector2(x,hull.Rect.Y + region.BakeOffset.Y);
                var bottom = top - Vector2.UnitY * hull.Rect.Height;
                var spans = new List<(float Start,float End)>();
                foreach (var face in walk)
                {
                    if (face.Clip(bottom,top,out float lo,out float hi)) { spans.Add((lo,hi)); }
                }
                spans.Sort();
                for (int i = 0; i < spans.Count; i++)
                {
                    var (lo,hi) = spans[i];
                    while (i+1 < spans.Count && spans[i+1].Start <= hi + 0.00001f)
                    { hi = Math.Max(hi,spans[++i].End); }
                    if ((hi-lo) * hull.Rect.Height <= 48) { continue; }
                    var span = new Portal(Vector2.Lerp(bottom,top,lo),Vector2.Lerp(bottom,top,hi));
                    if (region.StairsAt(span.Middle) == null && region.LadderAt(span.Middle) == null &&
                        !region.Blocked(region.ToWorld(span.A),region.ToWorld(span.B),shape))
                    { yield return new(span,hull,VerticalDirection.Both); }
                }
            }
        }
        var rect = hull.Rect;
        foreach (var ladder in region.Ladders)
        {
            var item = ladder.Item;
            float x = item.Position.X;
            float lo = Math.Max(rect.Y - rect.Height,item.Rect.Y - item.Rect.Height);
            float hi = Math.Min(rect.Y,item.Rect.Y);
            if (hi <= lo || x < rect.Left || x > rect.Right || item.IsHidden || item.NonInteractable) { continue; }
            var span = new Portal(new(x,lo),new(x,hi)).Offset(region.BakeOffset);
            if (shape.Climb && (shape.Actor == null || item.IsInteractable(shape.Actor)) && Visible(span))
            { yield return new(span,item,VerticalDirection.Both); }
        }
        foreach (var (stair,run) in region.StairRuns)
        {
            var line = run.A.Y <= run.B.Y ? run : new Portal(run.B,run.A);
            if (stair.IsDisabled || line.B.Y - line.A.Y < 1) { continue; }
            float bottom = rect.Y - rect.Height + region.BakeOffset.Y, top = rect.Y + region.BakeOffset.Y;
            float dy = line.B.Y - line.A.Y;
            float start = Math.Max(0,(bottom-line.A.Y)/dy), end = Math.Min(1,(top-line.A.Y)/dy);
            if (end <= start) { continue; }
            var span = new Portal(Vector2.Lerp(line.A,line.B,start),Vector2.Lerp(line.A,line.B,end));
            if (Visible(span)) { yield return new(span,stair,VerticalDirection.Both); }
        }

        bool Visible(Portal span) => islands.Any(island => island.Faces.Any(f =>
            f.Mode is NavAction.Walk or NavAction.Climb && f.Clip(span.A,span.B,out float lo,out float hi) && hi > lo));
    }

    internal static void DrawConnections(SpriteBatch batch, Camera cam)
    {
        float unit = 1 / cam.Zoom;
        var drawn = primary.drawnGaps;
        drawn.Clear();
        foreach (var snapshot in primary.snapshots.Values)
        {
            if (!Present(snapshot.Region)) { continue; }
            foreach (var marker in snapshot.VerticalMarkers)
            {
                if (marker.Equipment.Removed || marker.Equipment is Structure { IsDisabled: true }) { continue; }
                DrawVerticalMarker(batch, DrawPoint(snapshot.Region, marker.Segment.A),
                    DrawPoint(snapshot.Region, marker.Segment.B), marker.Direction, unit);
            }
            foreach (var link in snapshot.Connections)
            {
                var gap = link.Gap;
                float width = link.Shape.Right - link.Shape.Left;
                if (!Present(link.To) || drawn.ContainsKey(gap) ||
                    !NavigationWorld.Usable(gap, width, link.Shape) ||
                    gap.ConnectedWall != null && snapshot.BreachRevision != NavigationWorld.Instance.BreachRevision ||
                    link.ArrivalGap is Gap peer && (!NavigationWorld.Instance.ConnectedHatches(gap,peer,link.Shape,width) ||
                        drawn.ContainsKey(peer) || !NavigationWorld.Usable(peer, width, link.Shape))) { continue; }
                drawn.Add(gap, link.Shape.Crouches);
                if (link.ArrivalGap != null) { drawn[link.ArrivalGap] = link.Shape.Crouches; }
                var style = NavigationMarkers.Resolve(new(NavigationLayer.Connection, NavigationMark.Gap,
                    gap.WorldPosition, link.From.Key.Hull, InteractionId: gap.ID, RequiresCrouch: link.Shape.Crouches));
                var a = DrawPoint(link.From, link.Start);
                var b = DrawPoint(link.From, link.Via);
                var c = DrawPoint(link.To, link.Landing);
                var d = DrawPoint(link.To, link.End);
                // Keep the link distinguishable over the fill even at overview zoom.
                Segment(a, b); Segment(b, c); Segment(c, d);
                var mid = (b + c) / 2;
                GUI.DrawRectangle(batch, mid - new Vector2(3 * unit), new Vector2(6 * unit), Color.Black, true);
                GUI.DrawRectangle(batch, mid - new Vector2(2 * unit), new Vector2(4 * unit), style.Color, true);
                void Segment(Vector2 start, Vector2 end)
                {
                    if (Vector2.DistanceSquared(start, end) < 0.001f) { return; }
                    GUI.DrawLine(batch, start, end, Color.Black, width: 4 * unit);
                    GUI.DrawLine(batch, start, end, style.Color, width: 2 * unit);
                }
            }
        }

        static bool Present(Region r) => !r.Obsolete && r.Key.Hull?.Removed != true &&
            r.Key.Frame?.Removed != true && r.Key.Surface?.Active != false;
        static Vector2 DrawPoint(Region r,Vector2 point)
        {
            var p = r.Key.Surface != null ? r.ToWorld(point) :
                point + (r.FixedRoom ? Vector2.Zero : r.Key.Frame?.DrawPosition ?? Vector2.Zero);
            return new(p.X,-p.Y);
        }
    }

    private static void DrawVerticalMarker(SpriteBatch batch, Vector2 a, Vector2 b, VerticalDirection direction, float unit)
    {
        float length = Vector2.Distance(a,b);
        if (length < 2 * unit) { return; }
        var axis = (b-a) / length;
        var side = new Vector2(-axis.Y,axis.X);
        bool oneWay = (direction & VerticalDirection.OneWay) != 0;
        bool up = (direction & VerticalDirection.Ascend) != 0;
        bool down = (direction & VerticalDirection.Drop) != 0;
        if (up) { Arrow(a,b,axis,NavigationMark.Ascend); }
        if (down) { Arrow(up ? b : a,up ? a : b,up ? -axis : axis,NavigationMark.Drop); }
        if (oneWay)
        {
            var bar = side * Math.Min(5 * unit,length * 0.25f);
            GUI.DrawLine(batch,a-bar,a+bar,ColorFor(NavigationMark.OneWay),width:2 * unit);
        }

        Color ColorFor(NavigationMark mark) => NavigationMarkers.Resolve(new(NavigationLayer.Connection, mark,
            new Vector2(a.X, -a.Y), OneWay: oneWay)).Color;

        void Arrow(Vector2 start, Vector2 end, Vector2 dir, NavigationMark tag)
        {
            var color = ColorFor(tag);
            float size = Math.Min(7 * unit,length * 0.35f);
            var basePoint = end - dir * size;
            var wing = side * (size * 0.55f);
            GUI.DrawLine(batch,up && down ? (start+end)/2 : start,end,color,width:2 * unit);
            GUI.DrawLine(batch,basePoint+wing,end,color,width:2 * unit);
            GUI.DrawLine(batch,basePoint-wing,end,color,width:2 * unit);
        }
    }

}
