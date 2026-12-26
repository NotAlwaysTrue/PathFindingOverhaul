using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

[Flags]
internal enum VerticalDirection : byte
{
    None = 0, Ascend = 1, Drop = 2, OneWay = 4, Both = Ascend | Drop
}

internal readonly record struct Crossing(Face To, Portal Edge, Vector2 Landing, Gap? Gap = null, bool Action = false,
    Gap? ArrivalGap = null, Vector2? Entry = null, PlatformDrop? Drop = null, bool RequiresWater = false)
{
    internal Vector2 Via => Entry ?? Edge.Middle;
    internal bool IsPassageSpan => Action && Gap != null && Edge.A != Edge.B;
}

internal sealed partial class NavigationWorld
{
    internal IEnumerable<Crossing> Crossings(Face face, AgentShape shape, float gapWidth, Vector2 start, Vector2 end,
        bool upstream = false, bool ignoreDoorAccess = false)
    {
        if (face.Region.Obsolete) { yield break; }
        if (face.Region.HeightVariant && !face.Region.PassagesPrepared) { GetPassageAnchors(face.Region); }
        if (!upstream && face.Region.Platforms != null)
        {
            foreach (var drop in PlatformExits(face, shape)) { yield return drop; }
        }
        // Docking links cross coordinate frames. Include them in the origin flood
        // before filtering either vessel, then evaluate the same ports at query time.
        if (shape.Character && face.Region.Key.Hull is Hull portRoom &&
            dockingRooms.TryGetValue(portRoom,out var ports))
        {
            foreach (var port in ports)
            {
                var from = dockingAnchors[port];
                if (DockPeer(port,shape,gapWidth) is not { } target) { continue; }
                var room = Geometry(RegionKey.Room(target.Hull),shape);
                foreach (var band in PassageOverlaps(face,from.Gap,room,target.Gap))
                {
                    foreach (var point in PassagePoints(face,band,shape)) { yield return point; }
                }
                // Ladder ends can stop short of the hatch plane.
                if (!GetPassageAnchors(face.Region).TryGetValue(from.Gap,out var anchor) || anchor.Face != face ||
                    !GetPassageAnchors(room).TryGetValue(target.Gap,out var peer)) { continue; }
                var at = face.Region.ToWorld(anchor.Portal);
                var landing = room.ToWorld(peer.Portal);
                if (FitsOpening(from.Gap,at,shape) && FitsOpening(target.Gap,landing,shape) &&
                    !face.Region.Blocked(at,face.Region.ToWorld(anchor.Point),shape,face.Mode) &&
                    !room.Blocked(landing,room.ToWorld(peer.Point),shape,peer.Face.Mode))
                { yield return new(peer.Face,new(at,at),landing,from.Gap,true,target.Gap); }
            }
        }
        if (!frozen && !preparing)
        {
            foreach (var c in ComputeCrossings(face,shape,gapWidth,start,end,upstream,ignoreDoorAccess)) { yield return c; }
            yield break;
        }
        if (shape.Character && breachedWalls.Count != 0 &&
            GetBreachIndex(shape)?.Faces.GetValueOrDefault(face) is { } breaches)
        {
            foreach (var crossing in BreachCrossings(face,shape,gapWidth,breaches)) { yield return crossing; }
        }
        foreach (var c in StaticExits(face,shape,start,end))
        {
            // TraceToStart visits ordinary neighbors before following incoming transitions.
            if (upstream && c.To.Region == face.Region && c.Gap == null && !c.Action) { continue; }
            if (!ResolveExit(face,c,shape,gapWidth,ignoreDoorAccess,out var exit)) { continue; }
            if (exit.IsPassageSpan)
            {
                foreach (var point in PassagePoints(face,exit,shape)) { yield return point; }
            }
            else { yield return exit; }
        }
        if (face.Region.Key.Hull==null)
        { foreach (var crossing in ShellCrossings(face,shape)) { yield return crossing; } }
        if (!shape.Character) { yield break; }
        if (face.Region.Key.Hull is Hull hull)
        {
            foreach (var gap in face.Region.Openings.Keys)
            {
                if (gap.IsRoomToRoom || !Usable(gap,gapWidth,shape,ignoreDoorAccess)) { continue; }
                foreach (var crossing in ExteriorPassages(face,gap,hull,shape)) { yield return crossing; }
            }
        }
        else if (OutsideGaps(face.Region.Key,shape) is { } openings)
        {
            foreach (var (gap,inside) in openings)
            {
                if (!Usable(gap,gapWidth,shape,ignoreDoorAccess)) { continue; }
                foreach (var crossing in ExteriorPassages(face,gap,inside,shape)) { yield return crossing; }
            }
        }
    }

    // Used by both the general crossing iterator and searches over frozen
    // interiors. Only the geometry is baked. Door access and width stay live.
    internal static bool ResolveExit(Face face, Crossing c, AgentShape shape, float gapWidth,
        bool ignoreDoorAccess, out Crossing exit)
    {
        exit = default;
        if (c.To.Region.Obsolete || c.Gap != null && !Usable(c.Gap,gapWidth,shape,ignoreDoorAccess)) { return false; }
        var edge = new Portal(face.Region.ToWorld(c.Edge.A),face.Region.ToWorld(c.Edge.B));
        var landing = c.To.Region.ToWorld(c.Landing);
        if (c.Gap is Gap gap)
        {
            if (edge.A != edge.B)
            {
                if (!c.Action)
                {
                    if (!ClipOpening(edge,gap,shape,out edge)) { return false; }
                    landing = edge.Middle;
                }
            }
            else if (!FitsOpening(gap,edge.Middle,shape) ||
                face.Region.Blocked(edge.Middle,landing,shape,face.Mode) ||
                c.To.Region.Blocked(edge.Middle,landing,shape,c.To.Mode)) { return false; }
        }
        exit = c with { Edge = edge, Landing = landing };
        return true;
    }

    private Crossing[] StaticExits(Face face, AgentShape shape, Vector2 start, Vector2 end)
    {
        if (face.StaticExits != null) { return face.StaticExits; }
        var region = face.Region;
        if (frozen && !region.HeightVariant) { return []; }
        if (region.HeightVariant) { shape = MinimumCharacterShape with { StandingOffset = region.WalkOffset }; }
        return face.StaticExits = ComputeCrossings(face,Profile(shape),shape.Right-shape.Left,start,end,false,structuralDoors:true)
            .Where(c => (c.To.Region.Key.Hull == null) == (region.Key.Hull == null) &&
                c.To.Region.Key.Frame == region.Key.Frame && c.To.Region.Key.Surface == region.Key.Surface)
            .Select(c => c with { Edge = new(region.ToLocal(c.Edge.A),region.ToLocal(c.Edge.B)), Landing = c.To.Region.ToLocal(c.Landing) }).ToArray();
    }

    private IEnumerable<Crossing> ComputeCrossings(Face face, AgentShape shape, float gapWidth, Vector2 start, Vector2 end,
        bool upstream, bool ignoreDoorAccess = false, bool structuralDoors = false)
    {
        var region = face.Region;
        bool staticOnly = structuralDoors && (frozen || preparing);
        // A forward search starts on a proven island. Following a valid edge
        // proves its destination without flooding every island in the next tile.
        Region Neighbor(RegionKey key) => Geometry(key, shape);
        if (!upstream) foreach (var n in face.Neighbors)
        {
            var edge = new Portal(region.ToWorld(n.Edge.A),region.ToWorld(n.Edge.B));
            yield return new(n.Face, edge, edge.Middle);
        }
        if (region.Key.Hull is Hull hull)
        {
            IEnumerable<Gap> gaps = staticOnly ? bakedPassages.GetValueOrDefault(hull) ?? [] : hull.ConnectedGaps;
            foreach (var gap in gaps)
            {
                if (staticOnly && !gap.IsRoomToRoom) { continue; }
                bool usable = structuralDoors && gap.ConnectedDoor != null &&
                    (region.RequiresDockingAccess || HiddenInteriorDoor(gap))
                    ? DockingOpening(gap,gapWidth,shape) : Usable(gap,gapWidth,shape,ignoreDoorAccess);
                if (!usable) { continue; }
                var peer = upstream || gap.IsRoomToRoom ? gap.linkedTo.OfType<Hull>().FirstOrDefault(h => h != hull) : null;
                Hull from = upstream ? peer ?? hull : hull;
                if (gap.IsRoomToRoom && peer != null && peer.Submarine == hull.Submarine)
                {
                    foreach (var band in PassageOverlaps(face,gap,Neighbor(RegionKey.Room(peer))))
                    {
                        if (staticOnly) { yield return band; }
                        else { foreach (var point in PassagePoints(face,band,shape)) { yield return point; } }
                    }
                }
                var crossing = ThroughGap(face, gap, from, shape);
                if (crossing.HasValue) { yield return crossing.Value; }
            }
            // Adjacent hull rectangles can split one open room without having a Gap entity.
            foreach (var other in AdjacentRooms(hull))
            {
                foreach (var c in Seams(face, Neighbor(RegionKey.Room(other))))
                {
                    bool covered = false;
                    foreach (var gap in hull.ConnectedGaps)
                    {
                        if (!gap.linkedTo.Contains(other))
                        {
                            // A thin third hull can fill the hatch frame while the
                            // gap links the decks directly. Entering that hull must
                            // operate the same hatch, even when approaching from below.
                            if (!FillsHatch(gap,other)) { continue; }
                            covered = true;
                            if (Usable(gap,gapWidth,shape,ignoreDoorAccess) &&
                                ClipOpening(c.Edge,gap,shape,out var entry))
                            { yield return new(c.To,entry,entry.Middle,gap); }
                            continue;
                        }
                        if (!CoversSeam(gap,c.Edge,shape)) { continue; }
                        covered = true;
                        // A stair can cross a wide open stairwell far from the
                        // center of its Gap. Use the shared part of the opening.
                        // Doors still require their actionable center crossing.
                        if (gap.ConnectedDoor == null && Usable(gap,gapWidth,shape) &&
                            ClipOpening(c.Edge,gap,shape,out var opening))
                        { yield return new(c.To,opening,opening.Middle,gap); }
                    }
                    if (!covered) { yield return c; }
                }
            }
        }
        else
        {
            var k = region.Key;
            if (k.IsOcean) foreach (var (dx, dy) in Directions)
            {
                var neighbor = new RegionKey(null, k.X + dx, k.Y + dy);
                if (!InBounds(neighbor, start, end)) { continue; }
                if (!region.Boundary.Any(e => e.Face == face && TileSide(e.Edge, k, dx, dy))) { continue; }
                foreach (var c in Seams(face, Neighbor(neighbor))) { yield return c; }
            }
            if (staticOnly) { yield break; }
            foreach (var crossing in ShellCrossings(face,shape)) { yield return crossing; }
            if (shape.Character && OutsideGaps(k, shape) is { } gaps)
            {
                foreach (var (gap, inside) in gaps)
                {
                    if (!Usable(gap, gapWidth, shape, ignoreDoorAccess)) { continue; }
                    var c = ThroughGap(face, gap, inside, shape);
                    if (c.HasValue) { yield return c.Value; }
                }
            }
        }
    }
}
