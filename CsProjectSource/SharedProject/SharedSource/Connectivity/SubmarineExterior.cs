using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal sealed partial class NavigationWorld
{
    private sealed class SeaContact(Face face,Vector2 local)
    {
        internal readonly Face ShellFace = face;
        internal readonly Vector2 Local = local;
        internal Vector2 World;
        internal Face? SeaFace;
        internal RegionKey Tile;
    }

    private sealed class ShellIndex
    {
        internal readonly Dictionary<Region,List<SeaContact>> Shells = new();
        internal readonly Dictionary<RegionKey,List<SeaContact>> Tiles = new();
        internal readonly Dictionary<Region,(Vector2 Position,float Angle,bool Active)> Offsets = new();
        internal double Checked = -1;
    }
    private readonly Dictionary<(int,int,int,int,bool,Submarine?),ShellIndex> shellIndexes = new();

    private ShellIndex GetShellIndex(AgentShape shape)
    {
        shape = MeshShape(shape);
        var key = (shape.Left,shape.Bottom,shape.Right,shape.Top,shape.Character,shape.Vessel);
        if (!shellIndexes.TryGetValue(key,out var index)) { shellIndexes.Add(key,index = BuildShellIndex(shape)); }
        if (index.Checked == Timing.TotalTime) { return index; }
        index.Checked = Timing.TotalTime;
        foreach (var (region,contacts) in index.Shells)
        {
            var pose = (region.Offset,region.Key.Surface?.Body.Rotation ?? 0,region.Key.Surface?.Active ?? true);
            if (index.Offsets.TryGetValue(region,out var previous) && pose == previous) { continue; }
            foreach (var contact in contacts)
            {
                if (index.Tiles.TryGetValue(contact.Tile,out var old)) { old.Remove(contact); }
                contact.World = region.ToWorld(contact.Local);
                contact.Tile = RegionKey.Ocean(contact.World);
                contact.SeaFace = pose.Item3 && InBounds(contact.Tile,contact.World,contact.World)
                    ? Geometry(contact.Tile,shape).Project(contact.World,0.1f,raw:true).Face : null;
                if (contact.SeaFace == null) { continue; }
                if (!index.Tiles.TryGetValue(contact.Tile,out var list)) { index.Tiles[contact.Tile] = list = []; }
                list.Add(contact);
            }
            index.Offsets[region] = pose;
        }
        return index;
    }

    private ShellIndex BuildShellIndex(AgentShape shape)
    {
        var index = new ShellIndex();
        var frames = Submarine.Loaded.Where(s => !ExteriorObstacles.IsFixedScene(s) &&
                (shape.Character || shape.Vessel != null && !shape.Vessel.IsConnectedTo(s)))
            .Select(RegionKey.Shell).Concat(MovingSurfaces.Select(s => new RegionKey(null,0,0,Surface:s)));
        foreach (var frame in frames)
        {
            var region = Geometry(frame,shape);
            if (region.Boundary.Count == 0) { continue; }
            var points = region.Boundary.SelectMany(e => new[]{e.Edge.A,e.Edge.B}).ToArray();
            float left=points.Min(p=>p.X),right=points.Max(p=>p.X),bottom=points.Min(p=>p.Y),top=points.Max(p=>p.Y);
            var contacts = new List<SeaContact>();
            foreach (var (face,edge) in region.Boundary)
            {
                if (!(edge.A.X==edge.B.X && (edge.A.X==left || edge.A.X==right)) &&
                    !(edge.A.Y==edge.B.Y && (edge.A.Y==bottom || edge.A.Y==top))) { continue; }
                int count = Math.Max(1,(int)Math.Ceiling(Vector2.Distance(edge.A,edge.B)/512));
                for (int i=0;i<count;i++) { contacts.Add(new(face,Vector2.Lerp(edge.A,edge.B,(i+0.5f)/count))); }
            }
            index.Shells.Add(region,contacts);
        }
        return index;
    }

    internal RegionKey OpenWaterKey(Vector2 point,AgentShape shape,Submarine? preferred=null)
    {
        if (ExteriorObstacles.IsFixedScene(preferred)) { return RegionKey.Ocean(point); }
        if (GetShellIndex(shape) is ShellIndex index)
        {
            foreach (var region in index.Shells.Keys)
            {
                float margin=ExteriorObstacles.ShellMargin+Math.Max(shape.High.Length(),shape.Low.Length());
                if (region.Key.Surface is MovingSurface surface)
                {
                    if (preferred != null || !surface.Active || !surface.Near(point,margin)) { continue; }
                }
                else if (region.Key.Exterior is Submarine sub)
                {
                    if (sub.Removed || preferred != null && sub != preferred || shape.Vessel?.IsConnectedTo(sub) == true) { continue; }
                    var p=point-sub.WorldPosition; var r=sub.Borders;
                    if (p.X<r.Left-margin || p.X>r.Right+margin || p.Y<r.Y-r.Height-margin || p.Y>r.Y+margin) { continue; }
                }
                if (region.Project(point,0.1f,raw:true).Face!=null) { return region.Key; }
            }
        }
        return RegionKey.Ocean(point);
    }

    private IEnumerable<Crossing> ShellCrossings(Face face,AgentShape shape)
    {
        var key=face.Region.Key;
        if (GetShellIndex(shape) is not ShellIndex index) { yield break; }
        if (key.IsShell && index.Shells.TryGetValue(face.Region,out var contacts))
        {
            foreach (var c in contacts)
            {
                if (c.ShellFace==face && c.SeaFace!=null && ContactOpen(c,shape))
                { yield return new(c.SeaFace,new(c.World,c.World),c.World); }
            }
        }
        else if (index.Tiles.TryGetValue(key,out var incoming))
        {
            foreach (var c in incoming)
            {
                if (c.SeaFace==face && ContactOpen(c,shape))
                { yield return new(c.ShellFace,new(c.World,c.World),c.World); }
            }
        }
    }

    // Both sides of a frame transition must accept the point in world space.
    private bool ContactOpen(SeaContact contact,AgentShape shape) =>
        preparing || !(contact.ShellFace.Region.Key.Exterior is Submarine hull && shape.Vessel?.IsConnectedTo(hull) == true) &&
        !contact.ShellFace.Region.Blocked(contact.World,contact.World,shape) &&
        !OceanClearanceBlocked(contact.World,contact.World,shape,null) &&
        !ExteriorObstacles.SegmentBlocked(contact.ShellFace.Region.Key,contact.World,contact.World,shape) &&
        !ExteriorObstacles.Blocked(contact.World,contact.World,shape);

    private bool ShellReachable(FaceIsland island,AgentShape shape,ReachMap origins)
    {
        var region = island.Faces[0].Region;
        if (GetShellIndex(shape) is ShellIndex index && index.Shells.TryGetValue(region,out var contacts))
        {
            foreach (var contact in contacts)
            {
                if (contact.ShellFace.Island == island && contact.SeaFace is Face sea &&
                    origins.Known.GetValueOrDefault(sea.Island) && ContactOpen(contact,shape)) { return true; }
            }
        }
        if (region.Key.Surface != null || OutsideGaps(region.Key,shape) is not { } openings) { return false; }
        foreach (var (gap,hull) in openings)
        {
            var room = Geometry(RegionKey.Room(hull),shape);
            if (!Usable(gap,0,shape)) { continue; }
            foreach (var anchor in SideAnchors(room,gap,shape))
            {
                if (origins.Known.GetValueOrDefault(anchor.Face.Island) &&
                    ThroughGap(anchor.Face,gap,hull,shape,anchor) is Crossing exit && exit.To.Island == island) { return true; }
            }
        }
        return false;
    }
}
