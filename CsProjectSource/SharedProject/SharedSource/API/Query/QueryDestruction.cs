using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class QueryKernel
{
    private bool breakingDoors;
    private bool Allows(NavDestruction kind) => (request.AllowedDestruction & kind) != 0;

    private NavDestructionTarget? DestructiveApproach(Location from,Location to)
    {
        if (!profile.CanInteract) { return null; }
        if (Allows(NavDestruction.Door))
        {
            // Search through breakable doors only after all ordinary detours failed.
            // The speculative tail is never handed to the caller.
            breakingDoors = true;
            try
            {
                if (Route(from,to,false))
                {
                    int i = path.FindIndex(static n => n.Action == NavAction.BreakDoor);
                    if (i >= 0 && path[i].Interaction is { } op)
                    {
                        var gate = world.Gates[op.PassageId];
                        path.RemoveRange(i+1,path.Count-i-1);
                        path[i] = path[i] with { Interaction = null };
                        return new(NavDestruction.Door,gate.Door.Id,null,gate.Door.Position);
                    }
                }
            }
            finally { breakingDoors = false; }
        }
        if (world.Face(from.Face).Sea && world.Face(to.Face).Sea)
        { return ExteriorTarget(from,to); }
        return Allows(NavDestruction.Wall | NavDestruction.Item) && TryIndoorTarget(from,to,out var target)
            ? target : null;
    }

    private bool BreakDoor(Location at,QGate gate,Vector2 via)
    {
        if (!breakingDoors || !gate.Breakable || at.Mode == NavAction.Climb) { return false; }
        var face = world.Face(at.Face);
        var box = Box(at.Mode);
        var axis = gate.Horizontal ? Vector2.UnitX : Vector2.UnitY;
        float side = Vector2.Dot(at.Point-gate.Center,axis);
        if (side == 0) { return false; }
        float inset = (gate.Horizontal ? box.Right : box.Top)+8;
        var desired = via+axis*(Math.Sign(side)*inset);
        var point = Closest(face,desired,at.Mode);
        if (Vector2.DistanceSquared(point,desired) > 0.01f && face.Hull is ushort room &&
            Supported(room,at.Point,desired,at.Mode) && Supported(room,desired,via,at.Mode))
        { point = desired; }
        if (Vector2.Dot(point-gate.Center,axis)*Math.Sign(side) < inset-1 ||
            Vector2.DistanceSquared(point,gate.Door.Position) > 130*130 ||
            !Clear(face,at.Point,point,box) || !Clear(face,point,via,box) ||
            !Clear(face,point,gate.Door.Position,default)) { return false; }
        steps.Add(new(at with { Point = point },NavAction.BreakDoor,
            new NavInteraction(NavOperation.None,point,gate.Door.Id,gate.Id)));
        return true;
    }

    private NavDestructionTarget? ExteriorTarget(Location from,Location to)
    {
        var source = world.Face(from.Face);
        var box = Box(from.Mode);
        foreach (var (index,kind) in world.BreakableTerrain)
        {
            if (!Allows(kind) || world.Inactive.Contains(index)) { continue; }
            Check();
            var pose = world.Poses[index];
            var a = pose.Local(from.Point);
            var b = pose.Local(to.Point);
            float enter = 1;
            foreach (var solid in world.Map.Parts[index].Solids)
            {
                Check();
                if (solid.Outside && ExteriorObstacles.SweepBounds(solid.Points,a,b,default,out var hit))
                { enter = Math.Min(enter,hit.Start); }
            }
            if (enter <= 0 || enter >= 1 || Hit(source,from.Point,to.Point,box,out _,out _,index)) { continue; }
            var contact = Vector2.Lerp(from.Point,to.Point,enter);
            float distance = Vector2.Distance(from.Point,contact);
            if (distance <= 0) { continue; }
            var point = Vector2.Lerp(contact,from.Point,Math.Min(1,(box.High.Length()+22)/distance));
            if (Vector2.DistanceSquared(point,contact) > 120*120 || !Project(point,0,out var near) ||
                !world.Face(near.Face).Sea || !Route(from,near,true)) { continue; }
            return new(kind,null,null,contact);
        }
        return null;
    }

    // As in Navigator.ApproachWall, verify both legs but return only the approach.
    private bool TryIndoorTarget(Location from,Location to,out NavDestructionTarget? result)
    {
        result = default;
        var source = world.Face(from.Face);
        var target = world.Face(to.Face);
        if (source.Hull == null || target.Hull == null || source.Sub is not ushort sub ||
            target.Sub != sub || world.ProtectedVessels.Contains(sub)) { return false; }
        int index = source.Part;
        if (index == 0) // Temporary flooded triangles are stored in world space.
        {
            index = Array.FindIndex(world.Interior,p => p.Owner == sub);
            if (index <= 0) { return false; }
        }
        var part = world.Interior[index];
        var pose = world.Poses[index];
        var a = pose.Local(from.Point);
        var b = pose.Local(to.Point);
        solids.Clear();
        part.Obstacles.Collect(Vector2.Min(a,b),Vector2.Max(a,b),solids);
        QSolid? barrier = null;
        float enter = 1, exit = 0;
        foreach (int i in solids)
        {
            Check();
            var solid = part.Solids[i];
            if (!Blocks(solid) || !ExteriorObstacles.SweepBounds(solid.Points,a,b,default,out var hit,0.01f) ||
                hit.Start >= enter) { continue; }
            enter = hit.Start;
            exit = hit.End;
            barrier = solid;
        }
        if (barrier == null || enter <= 0 || exit >= 1) { return false; }
        var contact = Vector2.Lerp(a,b,enter);
        int? section = null;
        Vector2 normal;
        if (barrier.Wall is { } wall && Allows(NavDestruction.Wall))
        {
            section = wall.Section(contact);
            if ((uint)section.Value >= wall.Intact.Length || !wall.Intact[section.Value]) { return false; }
            normal = new(-wall.Axis.Y,wall.Axis.X);
        }
        else if (barrier.Item is ushort id && Allows(NavDestruction.Item) && world.BreakableItems.Contains(id))
        { normal = Vector2.Normalize(b-a); }
        else { return false; }
        if (Vector2.Dot(normal,b-a) < 0) { normal = -normal; }
        var opposite = contact + normal*Vector2.Dot(normal,(b-a)*(exit-enter));
        var aim = pose.World((contact+opposite)*0.5f);
        var box = Box(from.Mode);
        float pad = Math.Abs(normal.X)*box.Right + Math.Abs(normal.Y)*box.Top + 8;
        if (!Project(pose.World(contact)-normal*pad,80,out var near) ||
            !Project(pose.World(opposite)+normal*pad,80,out var far) ||
            !Inside(near) || !Inside(far) ||
            Vector2.Dot(near.Point-pose.World(contact),normal) >= 0 ||
            Vector2.Dot(far.Point-pose.World(opposite),normal) <= 0 ||
            near.Mode == NavAction.Walk && far.Point.Y-near.Point.Y > 50) { return false; }

        // Reject a second solid, including a different wall on the same partition.
        var start = pose.Local(near.Point);
        var end = pose.Local(far.Point);
        if (!ExteriorObstacles.SweepBounds(barrier.Points,start,pose.Local(aim),default,out var reach) ||
            barrier.Wall is { } structure && structure.Section(Vector2.Lerp(start,pose.Local(aim),reach.Start)) != section)
        { return false; }
        solids.Clear();
        part.Obstacles.Collect(Vector2.Min(start,end)+box.Low,Vector2.Max(start,end)+box.High,solids);
        foreach (int i in solids)
        {
            Check();
            var solid = part.Solids[i];
            if (barrier.Wall != null && ReferenceEquals(solid.Wall,barrier.Wall) ||
                barrier.Item != null && solid.Item == barrier.Item) { continue; }
            if (Blocks(solid) &&
                ExteriorObstacles.SweepBounds(solid.Points,start,end,box,out _,0.01f)) { return false; }
        }
        if (!Route(far,to,false) || !Route(from,near,false)) { return false; }
        result = new(section.HasValue ? NavDestruction.Wall : NavDestruction.Item,
            barrier.Wall?.Id ?? barrier.Item,section,aim);
        return true;

        bool Inside(Location point) => world.Face(point.Face) is { Hull: not null } face && face.Sub == sub &&
            Vector2.DistanceSquared(point.Point,aim) < 110*110;
    }
}
