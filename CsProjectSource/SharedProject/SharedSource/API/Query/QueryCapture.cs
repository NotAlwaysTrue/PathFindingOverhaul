using Barotrauma;
using Barotrauma.Items.Components;
using Vector2 = System.Numerics.Vector2;
using XVector = Microsoft.Xna.Framework.Vector2;

namespace PathFindingOverhaul;

internal static class QueryVectors
{
    internal static Vector2 Numeric(this XVector value) => new(value.X,value.Y);
    internal static Vector2[] Numeric(this IEnumerable<XVector> values) => values.Select(Numeric).ToArray();
}

internal sealed partial class NavigationWorld
{
    internal int QueryRevision { get; private set; }

    // Geometry is shared with crew navigation. Permission and reach checks are
    // profile-specific and run later, without retaining live gaps or controllers.
    internal static QStack? QueryStack(Gap gap, bool open, out int below, out int above)
    {
        below = above = 0;
        var span = CombinedOpening(gap,null,out var doors,collect:true,query:true);
        var rect = gap.Rect;
        int down = rect.Y-rect.Height-span.Bottom, up = span.Top-rect.Y;
        if (down == 0 && up == 0) { return null; }
        if (open)
        {
            // Most openings have no closed neighbours. Only rescan when a
            // hypothetical opening could differ from the current one.
            var live = doors?.Exists(static g => g.ConnectedDoor is { IsFullyOpen:false, IsBroken:false }) == true
                ? LiveOpening(gap) : span;
            below = rect.Y-rect.Height-live.Bottom;
            above = live.Top-rect.Y;

        }
        List<QLeaf>? leaves = null;
        if (doors != null)
        {
            for (int i = doors.Count-1; i >= 0; i--)
            {
                var r = doors[i].Rect;
                if (r.Y <= span.Bottom || r.Y-r.Height >= span.Top) { doors.RemoveAt(i); }
            }
            if (gap.ConnectedDoor != null) { doors.Add(gap); }
            float center = rect.Y-rect.Height*0.5f;
            foreach (var other in doors)
            {
                if (other.ConnectedDoor is not { IsFullyOpen:false, IsBroken:false }) { continue; }
                if (ConflictingToggle(other,doors)) { return null; }
                if (other == gap) { continue; }
                var without = CombinedOpening(gap,null,out _,exclude:other,query:true);
                (leaves ??= []).Add(new(other.ID,without.Bottom-center,without.Top-center));
            }
        }
        var sections = new List<QSection>();
        CombinedOpening(gap,null,out _,query:true,snapshotSections:sections);
        return new(down,up,leaves?.ToArray() ?? [],sections.ToArray());
    }

    internal IEnumerable<(Region Mesh, AgentShape Shape)> QueryRegions()
    {
        foreach (var ((key,shape),entry) in regions)
        {
            if (entry.Mesh.Obsolete || entry.Mesh.HeightVariant || key.Hull?.Removed == true) { continue; }
            yield return (entry.Mesh,shape);
        }
    }

    internal IEnumerable<MovingSurface> QuerySurfaces => movingSurfaces.Values;
    internal IEnumerable<Region> QueryShells => GetShellIndex(MinimumCharacterShape).Shells.Keys;
    internal IEnumerable<(Face Face,XVector Point)> QueryContacts()
    {
        if (!shellIndexes.TryGetValue((0,0,0,0,true,null),out var index)) { yield break; }
        foreach (var contacts in index.Shells.Values)
        foreach (var c in contacts) { yield return (c.ShellFace,c.Local); }
    }

    internal IEnumerable<(Hull From,Gap Exit,Hull To,Gap Entry,Gap Middle)> QueryDocks()
    {
        foreach (var (port,(room,gap)) in dockingAnchors)
        {
            if (port.DockingTarget is not { } peer || !dockingAnchors.TryGetValue(peer,out var other) ||
                DockingRoute.MiddleOpening(port,peer) is not { Removed:false, IsDisabled:false, Open: > 0.05f } middle) { continue; }
            yield return (room,gap,other.Hull,other.Gap,middle);
        }
    }
}

internal sealed partial class MovingSurface
{
    // Fixed ice and destructible objects have no shell. Use the same filtered
    // body-local outlines as the simulation, including circular fixtures.
    internal void CopyQuerySolids(QPart part)
    {
        foreach (var polygon in polygons) { part.Add(new(polygon.Numeric(),true)); }
    }
}

internal sealed partial class Region
{
    internal void CopyQuerySolids(QPart part, Dictionary<ushort,SelectiveColliderComponent> selective,
        Dictionary<ushort,Item> breakable)
    {
        if (obstacles == null) { return; }
        foreach (var obstacle in obstacles)
        {
            if (obstacle.Wall) { continue; }
            if (obstacle.Selective is { } component) { selective[component.Item.ID] = component; }
            if (obstacle.Breakable is { } item) { breakable[item.ID] = item; }
            part.Add(new(obstacle.Points.Numeric(), Key.Hull == null, obstacle.Selective?.Item.ID) { Item = obstacle.Breakable?.ID });
        }
    }
}

// The capture object is confined to GameScreen.Update. No delegates or live
// references from this object are retained by QuerySnapshot.
internal sealed class QueryCapture
{
    private readonly List<(Submarine? Sub, MovingSurface? Surface)> transforms = [];
    private readonly Dictionary<ushort,SelectiveColliderComponent> selective = [];
    private readonly Dictionary<ushort,Item> breakable = [];
    private readonly Dictionary<int,IDamageable> terrain = [];
    private readonly Dictionary<FloorSource,int> floors = [];
    private readonly Dictionary<Item,(int Version,string[]? Species)> restrictions = [];
    private readonly System.Runtime.CompilerServices.ConditionalWeakTable<Face,Stable> stableIds = new();
    private sealed record Stable(long Id);
    internal long StableId(Face face)
    {
        if (!stableIds.TryGetValue(face,out var key)) stableIds.Add(face,key = new(++nextId));
        return key.Id;
    }
    private readonly Dictionary<ushort,(int First,int End)> flooded = [];
    private readonly HashSet<int> nearby = [];
    private QMap? map;
    private readonly List<(int Face,Vector2 Local)> contacts = [];
    private readonly List<ushort> roomIds = [];
    private readonly HashSet<ushort> present = [];

    private void AttachShells(QuerySnapshot state)
    {
        foreach (var (index,local) in contacts)
        {
            int part = state.Face(index).Part;
            if (state.Inactive.Contains(part)) { continue; }
            var p = state.Poses[part].World(local);
            nearby.Clear();
            state.Map.Parts[0].Faces.Collect(p,p,nearby);
            foreach (int j in nearby)
            {
                var f = state.Face(j);
                if (!f.Sea || f.Layer != 0 || Vector2.DistanceSquared(f.Closest(p),p) > 0.01f) { continue; }
                state.Link(index,new(j,new(p,p),p,World:true));
                state.Link(j,new(index,new(p,p),p,World:true));
                break;
            }
        }
    }
    private int revision;
    private Submarine[] loaded = [];
    private long nextId, wallRevision = -1, interiorBytes;
    private QPart[]? interior;

    // A destroyed wall changes collision fixtures without changing the baked
    // triangle IDs. Publish replacement collision data only on a revision.
    private void RefreshInterior(NavigationWorld world,QMap geometry)
    {
        var next = new QPart[geometry.Parts.Length];
        Dictionary<Submarine,int> owners = [];
        for (int i = 0; i < next.Length; i++)
        {
            var sub = transforms[i].Sub;
            if (sub != null) { owners[sub] = i; }
            next[i] = new(sub?.ID);
            foreach (var solid in geometry.Parts[i].Solids)
            { if (!solid.Outside) { next[i].Add(solid); } }
        }
        long wallBytes = 0;
        foreach (var wall in Structure.WallList)
        {
            if (wall.Removed || wall.IsDisabled || !wall.HasBody || wall.IsPlatform || wall.StairDirection != Direction.None) { continue; }
            int index = 0;
            XVector offset = default;
            if (wall.Submarine is { } sub)
            {
                if (ExteriorObstacles.IsFixedScene(sub)) { offset = sub.Position; }
                else if (!owners.TryGetValue(sub,out index)) { continue; }
            }
            QWall? barrier = null;
            if (index != 0 && wall.SectionCount > 0 && !wall.Indestructible && wall.Prefab.MinHealth <= 0)
            {
                // Mirror Structure.FindSectionIndex, including a short first section on flipped walls.
                var first = wall.Sections[0].rect;
                float length = wall.IsHorizontal ? wall.Rect.Width : wall.Rect.Height;
                float trim = Math.Max(0,Structure.WallSectionSize-(wall.IsHorizontal ? first.Width : first.Height));
                var axis = wall.DirectionUnit;
                var intact = new bool[wall.SectionCount];
                for (int i = 0; i < intact.Length; i++)
                { intact[i] = !wall.Sections[i].NoPhysicsBody && !wall.SectionBodyDisabled(i); }
                barrier = new(wall.ID,(wall.Position-axis*(length*0.5f+trim)).Numeric(),axis.Numeric(),Structure.WallSectionSize,intact);
                wallBytes += 72 + intact.Length;
            }
            foreach (var (body,polygon) in MeshMath.SolidPolygons(wall))
            {
                var points = MeshMath.WorldVertices(body,polygon);
                for (int j = 0; j < points.Length; j++) { points[j] += offset; }
                next[index].Add(new(points.Numeric(),false) { Wall = barrier });
            }
        }
        interiorBytes = wallBytes + next.Sum(p => p.Bytes);
        interior = next;
        wallRevision = world.BreachRevision;
    }

    private QMap Bake(NavigationWorld world)
    {
        transforms.Clear();
        selective.Clear();
        breakable.Clear();
        terrain.Clear();
        floors.Clear();
        int FloorIndex(FloorSource? source)
        {
            if (source == null) { return -1; }
            if (!floors.TryGetValue(source,out int index)) { floors.Add(source,index = floors.Count); }
            return index;
        }
        restrictions.Clear();
        List<QPart> parts = [];
        Dictionary<object,int> owners = [];
        int Part(Submarine? sub, MovingSurface? surface)
        {
            object owner = (object?)sub ?? (object?)surface ?? world;
            if (owners.TryGetValue(owner,out int i)) { return i; }
            owners.Add(owner,i = parts.Count);
            transforms.Add((sub,surface));
            parts.Add(new(sub?.ID));
            return i;
        }
        Part(null,null);
        // Reserve partition numbers in OpenWaterKey order (vessels, then moving terrain).
        // Room and face baking order must not decide which overlapping shell owns a point.
        foreach (var shell in world.QueryShells) { Part(shell.Key.Exterior,shell.Key.Surface); }
        var indices = new Dictionary<Face,int>();
        var faces = new List<QFace>();
        var layers = new Dictionary<NavBounds,int>();
        foreach (var (region,shape) in world.QueryRegions())
        {
            var key = region.Key;
            int part = Part(region.FixedRoom ? null : key.Frame,key.Surface);
            int layer = 0;
            if (!shape.Character)
            {
                if (!key.IsOcean) { continue; }
                NavBounds box = new(shape.Left,shape.Bottom,shape.Right,shape.Top);
                if (!layers.TryGetValue(box,out layer)) { layers.Add(box,layer = layers.Count+1); }

            }
            else { region.CopyQuerySolids(parts[part],selective,breakable); }
            var ramps = region.RampSnapshot()?.Select(r => new QRamp(r.Extension.Numeric())).ToArray();
            foreach (var face in region.RawFaces)
            {
                var v = face.Vertices;
                ushort? ladder = null;
                if (face.Has(NavTag.Climb))
                {
                    float best = float.MaxValue;
                    foreach (var l in region.Ladders)
                    {
                        float d = XVector.DistanceSquared(l.Item.WorldPosition,region.ToWorld(face.Center));
                        if (d < best) { best = d; ladder = l.Item.ID; }
                    }
                }
                long id = StableId(face);
                indices.Add(face,faces.Count);
                faces.Add(new(id,part,key.Frame?.ID,key.Hull?.ID,face.Tags,v[0].Numeric(),v[1].Numeric(),v[2].Numeric(),layer,
                    region.WalkOffset,ladder) {
                        Ramps = ramps,
                        Floor = face.Floor == null ? null : Array.ConvertAll(face.Floor,
                            f => (FloorIndex(f.First),FloorIndex(f.Second)))
                    });
            }
        }
        foreach (var (face,index) in indices)
        {
            List<QLink> edges = [];
            foreach (var edge in face.StaticExits ?? [])
            {
                if (indices.TryGetValue(edge.To,out int to))
                { edges.Add(new(to,new(edge.Edge.A.Numeric(),edge.Edge.B.Numeric()),edge.Landing.Numeric(),edge.Gap?.ID)); }
            }
            if (face.Region.Drops.TryGetValue(face,out var drops))
            {
                foreach (var drop in drops)
                {
                    if (!drop.Platform.Removed && !drop.Platform.IsDisabled && indices.TryGetValue(drop.To,out int to))
                    {
                        var room = face.Region.Key.Hull;
                        ushort? gate = null;
                        if (room != drop.To.Region.Key.Hull)
                        {
                            var gap = room?.ConnectedGaps.FirstOrDefault(g => !g.IsHorizontal &&
                                g.linkedTo.Contains(drop.To.Region.Key.Hull!) && drop.Start.X >= g.Rect.Left && drop.Start.X <= g.Rect.Right);
                            if (gap == null || gap.ConnectedDoor != null) continue;
                            gate = gap.ID;
                        }
                        edges.Add(new(to,new(drop.Start.Numeric(),drop.Start.Numeric()),drop.End.Numeric(),gate,NavAction.Drop,PlatformId:drop.Platform.ID));
                    }
                }
            }
            faces[index].Links = edges.ToArray();
        }
        contacts.Clear();
        foreach (var (face,point) in world.QueryContacts())
        { if (indices.TryGetValue(face,out int i)) { contacts.Add((i,point.Numeric())); } }
        foreach (var surface in world.QuerySurfaces)
        {
            bool baked = owners.ContainsKey(surface);
            int part = Part(null,surface);
            if (!baked) { surface.CopyQuerySolids(parts[part]); }
            if (Level.Loaded is { } level && ExteriorApproach.Target(level,surface.Body) is { } target)
            { terrain[part] = target; }
        }
        // Late arrivals have no baked shell. Keep them as obstacles in the base mesh.
        foreach (var sub in Submarine.Loaded)
        {
            if (sub.Removed || owners.ContainsKey(sub) || ExteriorObstacles.IsFixedScene(sub)) { continue; }
            var b = sub.Borders;
            var center = (sub.WorldPosition-sub.Position).Numeric();
            parts[Part(sub,null)].Add(new([center+new Vector2(b.Left,b.Y),center+new Vector2(b.Right,b.Y),
                center+new Vector2(b.Right,b.Y-b.Height),center+new Vector2(b.Left,b.Y-b.Height)],true));
        }
        var result = new QMap(parts.ToArray(),faces.ToArray());
        foreach (var (box,id) in layers) { result.Layers.Add(box,id); }
        result.Index();
        foreach (var (region,_) in world.QueryRegions())
        {
            if (region.Key.Hull is { } h && !result.Rooms.ContainsKey(h.ID)) { result.Rooms.Add(h.ID,[]); }
        }
        roomIds.Clear();
        roomIds.AddRange(result.Rooms.Keys);
        interior = null;
        revision = world.QueryRevision;
        loaded = Submarine.Loaded.ToArray();
        return result;
    }

    internal QuerySnapshot? Read()
    {
        var world = NavigationWorld.Instance;
        if (!world.Frozen) { return null; }
        if (map == null || revision != world.QueryRevision || !loaded.SequenceEqual(Submarine.Loaded)) { map = Bake(world); }
        if (interior == null || world.BreachRevision != wallRevision) { RefreshInterior(world,map); }
        var state = new QuerySnapshot(map,new QPose[transforms.Count]) { Version = NavMeshQuery.CurrentFrame, Interior = interior!, InteriorBytes = interiorBytes };
        if (Level.Loaded is { } level) { state.Bottom = level.BottomPos; state.Top = level.Size.Y; }
        for (int i = 0; i < transforms.Count; i++)
        {
            var (sub,surface) = transforms[i];
            if (sub?.Removed == true || sub?.PhysicsBody?.FarseerBody is { Enabled:false } || surface?.Active == false)
            { state.Inactive.Add(i); state.Poses[i] = QPose.Identity; continue; }
            float angle = surface?.Body.Rotation ?? 0;
            state.Poses[i] = new((sub?.Position ?? surface?.Position ?? default).Numeric(), MathF.Cos(angle), MathF.Sin(angle));
        }
        foreach (var sub in Submarine.Loaded)
        {
            if (sub.Removed || sub.PhysicsBody?.FarseerBody is { Enabled:false }) { continue; }
            var b = sub.GetDockedBorders();
            if (sub.GodMode) { state.ProtectedVessels.Add(sub.ID); }
            List<ushort> group = [sub.ID];
            foreach (var other in Submarine.Loaded)
            { if (other != sub && !other.Removed && sub.IsConnectedTo(other)) { group.Add(other.ID); } }
            state.Vessels.Add(sub.ID,new(new(b.Left,b.Y-b.Height,b.Right,b.Y),group.ToArray()));
        }
        foreach (var (id,c) in selective)
        { state.Switches[id] = new(!c.Item.Removed && c.ColliderEnabled,Array.ConvertAll(c.SpeciesAllowedToPass,s => s.Value)); }
        foreach (var (id,item) in breakable)
        {
            if (item.Removed) { state.RemovedItems.Add(id); }
            else if (WallApproach.CanCut(item) && !item.IsDisabled && !item.IsHidden && !item.NonInteractable)
            { state.BreakableItems.Add(id); }
        }
        foreach (var (part,obstacle) in terrain)
        {
            if (obstacle.Health > 0 && obstacle is not DestructibleLevelWall { Destroyed:true } && !state.Inactive.Contains(part))
            { state.BreakableTerrain[part] = obstacle is LevelObject ? NavDestruction.LevelObject : NavDestruction.LevelWall; }
        }
        state.Floors = new QSwitch[floors.Count];
        foreach (var (source,index) in floors)
        {
            var pass = source.Selective is { } c && state.Switches.TryGetValue(c.Item.ID,out var filter)
                ? filter.Pass : Array.Empty<string>();
            state.Floors[index] = new(source.Active,pass);
        }
        foreach (var ladder in Ladder.List)
        {
            var item = ladder.Item;
            state.Ladders[item.ID] = Target(item,NavOperation.Ladder);
        }
        AttachShells(state);
        flooded.Clear();
        present.Clear();
        foreach (var hull in Hull.HullList)
        {
            present.Add(hull.ID);
            if (hull.Removed || hull.IsDisabled) { state.RemovedRooms.Add(hull.ID); continue; }
            state.Risks[hull.ID] = new(hull.FireSources.Count,Math.Max(0,hull.LethalPressure/100f),
                Math.Clamp(hull.WaterPercentage/100f,0,1),Math.Clamp(1-hull.OxygenPercentage/100f,0,1));
            if (hull.WaterVolume > 0 && map.Rooms.ContainsKey(hull.ID)) { Flood(state,hull); }
        }
        foreach (ushort id in roomIds) { if (!present.Contains(id)) { state.RemovedRooms.Add(id); } }
        foreach (var gap in Gap.GapList)
        {
            if (gap.Removed) { continue; }
            var door = gap.ConnectedDoor;
            bool enabled = !gap.IsDisabled && !NavigationWorld.HiddenPassage(gap) && door?.Impassable != true;
            bool open = door == null ? NavigationWorld.OpenBreach(gap) : door.IsBroken || door.IsFullyOpen;
            var target = door == null ? default : Target(door.Item,NavOperation.Manual);
            bool canBreak = enabled && !open && target.Enabled && door is { IsFullyClosed:true } && WallApproach.CanCut(door.Item);
            if (door != null && (door.IsStuck || door.IsJammed || door.OpeningSpeed <= 0 ||
                door.IsOpen || door.toggleCooldownTimer > 0))
            { target = target with { Enabled = false }; }
            var controls = door == null || open || !target.Enabled ? [] : Controls(door,target);
            int below = 0, above = 0;
            QStack? stack = null;
            if (enabled && gap.IsHorizontal && gap.IsRoomToRoom && gap.ConnectedWall == null)
            {
                stack = NavigationWorld.QueryStack(gap,open,out below,out above);
                if (stack != null) { state.StackBytes += 56 + stack.Leaves.Length*12; }
            }
            state.Gates[gap.ID] = new(gap.ID,gap.WorldPosition.Numeric(),gap.IsHorizontal,gap.Size,
                enabled,open,target,controls,gap.ConnectedWall != null,below,above,stack,canBreak);
            if (!enabled) { continue; }
            Hull? a = null, b = null;
            foreach (var link in gap.linkedTo)
            {
                if (link is not Hull h || h.Removed || !map.Rooms.ContainsKey(h.ID)) { continue; }
                if (a == null) { a = h; } else { b = h; }
            }
            if (a == null) { continue; }
            if (b == null && !gap.IsRoomToRoom) { Exterior(state,a,gap); }
            else if (b != null && (flooded.ContainsKey(a.ID) || flooded.ContainsKey(b.ID) || gap.ConnectedWall != null))
            { JoinRooms(state,a,gap,b,gap,false); JoinRooms(state,b,gap,a,gap,false); }
        }
        foreach (var (from,exit,to,entry,middle) in world.QueryDocks()) { JoinRooms(state,from,exit,to,entry,true,middle.ID); }
        return state;
    }

    private QTarget Target(Item item, NavOperation method)
    {
        if (!restrictions.TryGetValue(item,out var rule) || rule.Version != item.TagsVersion)
        {
            // Optional whitelist for custom content. Selective colliders also
            // expose native species restrictions separately from item tags.
            const string prefix = "navspecies:";
            var tags = item.GetTags().Where(t => t.Value.StartsWith(prefix,StringComparison.OrdinalIgnoreCase))
                .Select(t => t.Value[prefix.Length..]).ToArray();
            restrictions[item] = rule = (item.TagsVersion,tags.Length == 0 ? null : tags);
        }
        var r = item.InteractionRect;
        NavBounds[]? triggers = null;
        if (item.Prefab.Triggers.Length > 0)
        {
            triggers = new NavBounds[item.Prefab.Triggers.Length];
            int n = 0;
            foreach (var trigger in item.Prefab.Triggers)
            {
                var bounds = item.TransformTrigger(trigger,true);
                triggers[n++] = new(bounds.Left,bounds.Y-bounds.Height,bounds.Right,bounds.Y);
            }
        }
        return new(item.ID,method,item.WorldPosition.Numeric(),item.InteractDistance,
            !item.Removed && !item.IsHidden && !item.NonInteractable && !item.IsDisabled && item.Condition > 0 &&
            item.ParentInventory == null, item.Prefab.InteractThroughWalls,rule.Species,
            HalfSize:new(r.Width*0.5f,r.Height*0.5f),Triggers:triggers,RequireTrigger:item.Prefab.RequireBodyInsideTrigger);
    }

    private QTarget[] Controls(Door door,QTarget manual)
    {
        List<QTarget> controls = [];
        if (door.HasIntegratedButtons && door.ToggleWhenClicked) { controls.Add(manual); }
        if (door.Item.Connections == null) { return controls.ToArray(); }
        foreach (var input in door.Item.Connections)
        {
            if (input.IsOutput || input.Name is not ("toggle" or "set_state")) { continue; }
            foreach (var output in input.Recipients)
            {
                if (!output.IsOutput || output.Name is not ("signal_out" or "trigger_out") ||
                    output.Item.GetComponent<Controller>() is not { } c || c.IsOutOfPower()) { continue; }
                string value = c.IsToggle && c.State ? c.FalseOutput : c.Output;
                if (string.IsNullOrEmpty(value) || value == "0" || c.IsToggle && input.Name == "toggle") { continue; }
                var item = c.Item;
                bool button = item.HasTag("button".ToIdentifier()) || item.Prefab.Identifier.Value.Contains("button",StringComparison.OrdinalIgnoreCase);
                var action = Target(item,button ? NavOperation.Button : NavOperation.Controller);
                if (c.UserPos != XVector.Zero) { action = action with { RequiredPosition = (item.WorldPosition+c.UserPos).Numeric() }; }
                controls.Add(action);
            }
        }
        return controls.ToArray();
    }

    private void Flood(QuerySnapshot state,Hull h)
    {
        if (h.Submarine?.PhysicsBody?.FarseerBody is { Enabled:false }) return;
        var r = h.WorldRect;
        float top = h.WaterPercentage > 99 ? r.Y : Math.Min(r.Y,h.WorldSurface);
        if (top <= r.Y-r.Height) { return; }
        state.Water[h.ID] = top;
        var world = NavigationWorld.Instance;
        int first = state.Map.Faces.Length+state.Wet.Count;
        var partition = world.Partition(h);
        if (partition == null) { Add(h.Rect,0); }
        else
        {
            for (int k = 0; k < partition.Cells.Count; k++)
            {
                var (bounds,owner) = partition.Cells[k];
                if (owner == h) { Add(bounds,k); }
            }
        }
        int end = state.Map.Faces.Length+state.Wet.Count;
        if (first == end) { return; }
        flooded[h.ID] = (first,end);
        if (partition != null)
        {
            for (int i = first; i < end; i += 2)
            for (int j = first; j < i; j += 2) { JoinWater(state,i,j); }
            foreach (var other in world.AdjacentRooms(h))
            {
                if (!flooded.TryGetValue(other.ID,out var peer) || world.Partition(other) == null ||
                    h.ConnectedGaps.Any(g => g.linkedTo.Contains(other))) { continue; }
                for (int i = first; i < end; i += 2)
                for (int j = peer.First; j < peer.End; j += 2) { JoinWater(state,i,j); }
            }
        }
        foreach (int i in state.Map.Rooms[h.ID])
        {
            var f = state.Face(i);
            var point = state.Poses[f.Part].World(f.Center);
            if (point.Y > top) { continue; }
            int wet = WetAnchor(state,first,end,point,out var at);
            if (Vector2.DistanceSquared(point,at) > 2) { continue; }
            state.Link(i,new(wet,new(point,point),at,World:true));
            state.Link(wet,new(i,new(at,at),point,World:true));
        }

        void Add(Microsoft.Xna.Framework.Rectangle cell,int index)
        {
            int x = r.X-h.Rect.X, y = r.Y-h.Rect.Y;
            Vector2 a = new(cell.Left+x,cell.Y-cell.Height+y);
            Vector2 c = new(cell.Right+x,Math.Min(top,cell.Y+y));
            if (c.Y <= a.Y) { return; }
            int id = state.Map.Faces.Length+state.Wet.Count;
            long key = -2L*h.ID-1-131072L*index;
            state.Wet.Add(new(key,0,h.Submarine?.ID,h.ID,NavTag.Swim,a,new(c.X,a.Y),c));
            state.Wet.Add(new(key-1,0,h.Submarine?.ID,h.ID,NavTag.Swim,a,c,new(a.X,c.Y)));
            state.WetIndex.Add(id,a,c);
            state.WetIndex.Add(id+1,a,c);
            var diagonal = new QPortal(a,c);
            state.Link(id,new(id+1,diagonal,diagonal.Middle,World:true));
            state.Link(id+1,new(id,diagonal,diagonal.Middle,World:true));
        }
    }

    // Each wet rectangle has a lower-right and an upper-left triangle.
    internal static void JoinWater(QuerySnapshot state,int i,int j)
    {
        var a = state.Face(i);
        var b = state.Face(j);
        var lo = Vector2.Max(a.A,b.A);
        var hi = Vector2.Min(a.C,b.C);
        if (hi.X == lo.X && hi.Y > lo.Y)
        {
            if (a.A.X == lo.X) { i++; } else { j++; }
        }
        else if (hi.Y == lo.Y && hi.X > lo.X)
        {
            if (a.C.Y == hi.Y) { i++; } else { j++; }
        }
        else { return; }
        var span = new QPortal(lo,hi);
        state.Link(i,new(j,span,span.Middle,World:true));
        state.Link(j,new(i,span,span.Middle,World:true));
    }

    private static int WetAnchor(QuerySnapshot state,int first,int end,Vector2 goal,out Vector2 point)
    {
        float best = float.PositiveInfinity;
        int result = -1;
        point = default;
        for (int i = first; i < end; i += 2)
        {
            var f = state.Face(i);
            var candidate = Vector2.Clamp(goal,f.A,f.C);
            float distance = Vector2.DistanceSquared(goal,candidate);
            if (distance >= best) { continue; }
            best = distance;
            point = candidate;
            result = QueryGeometry.Cross(f.C-f.A,point-f.A) <= 0 ? i : i+1;
            if (distance == 0) { break; }
        }
        return result;
    }

    private int Anchor(QuerySnapshot state,Hull h,Vector2 goal,out Vector2 point)
    {
        point = default;
        if (flooded.TryGetValue(h.ID,out var range) && goal.Y <= state.Water[h.ID])
        { return WetAnchor(state,range.First,range.End,goal,out point); }
        if (!state.Map.Rooms.TryGetValue(h.ID,out var faces)) { return -1; }
        float best = 160*160;
        int index = -1;
        foreach (int i in faces)
        {
            var f = state.Face(i);
            if ((f.Tags & (NavTag.Walk | NavTag.Climb)) == 0) { continue; }
            var pose = state.Poses[f.Part];
            var p = pose.World(f.Closest(pose.Local(goal)));
            float d = Vector2.DistanceSquared(p,goal);
            if (d < best) { point = p; best = d; index = i; }
        }
        return index;
    }

    private void JoinRooms(QuerySnapshot state,Hull a,Gap exit,Hull b,Gap entry,bool dock,ushort? middle = null)
    {
        int i = Anchor(state,a,exit.WorldPosition.Numeric(),out var p);
        int j = Anchor(state,b,entry.WorldPosition.Numeric(),out var q);
        if (i < 0 || j < 0) { return; }
        state.Link(i,new(j,new(p,p),q,exit.ID,dock ? NavAction.Dock :
            exit.ConnectedWall != null ? NavAction.Breach : null,dock ? entry.ID : null,true,middle));
    }

    private void Exterior(QuerySnapshot state,Hull h,Gap gap)
    {
        var p = gap.WorldPosition.Numeric();
        int i = Anchor(state,h,p,out var entry);
        if (i < 0) { return; }
        Vector2 normal = gap.IsHorizontal ? Vector2.UnitX : Vector2.UnitY;
        if (Vector2.Dot(normal,p-h.WorldPosition.Numeric()) < 0) { normal = -normal; }
        var goal = p + normal*128;
        state.Nearby(goal,128,nearby);
        foreach (int j in nearby)
        {
            var f = state.Face(j);
            if (!f.Sea || f.Layer != 0 || f.Sub != null && f.Sub != h.Submarine?.ID) { continue; }
            var pose = state.Poses[f.Part];
            var q = pose.World(f.Closest(pose.Local(goal)));
            if (Vector2.DistanceSquared(q,goal) > 128*128 || Vector2.Dot(q-p,normal) < 16) { continue; }
            NavAction? action = gap.ConnectedWall != null ? NavAction.Breach : null;
            state.Link(i,new(j,new(entry,entry),q,gap.ID,action,World:true));
            state.Link(j,new(i,new(q,q),entry,gap.ID,action,World:true));
        }
    }
}
