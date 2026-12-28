using System.Numerics;

namespace PathFindingOverhaul;

internal sealed partial class QueryKernel
{
    private bool breakingDoors;
    private int doorVisit;
    private float doorScore;
    private bool Allows(NavDestruction kind) => (request.AllowedDestruction & kind) != 0;

    private async ValueTask<NavDestructionTarget?> DestructiveApproach(Location from,Location to)
    {
        if (!profile.CanInteract) { return null; }
        if (doorVisit >= 0)
        {
            await Expand().ConfigureAwait(false);
            AppendVisits(doorVisit);
            Smooth();
            var gate = world.Gates[path[^1].Interaction!.Value.PassageId];
            path[^1] = path[^1] with { Interaction = null };
            return new(NavDestruction.Door,gate.Door.Id,null,gate.Door.Position);
        }
        if (world.Face(from.Face).Sea && world.Face(to.Face).Sea)
        { return await ExteriorTarget(from,to).ConfigureAwait(false); }
        return Allows(NavDestruction.Wall | NavDestruction.Item) ? await IndoorTarget(from,to).ConfigureAwait(false) : null;
    }

    // A waiting point is a terminal approach, never an edge through an unverified door.
    private bool DoorApproach(Location at,QGate gate,Vector2 via)
    {
        bool wait = request.AllowDoorWait && gate.Door.Id != 0 && gate.Controls.Length == 0 &&
            gate.Door.Allows(profile.Species);
        if (!wait && (!breakingDoors || !gate.Breakable || at.Mode == NavAction.Climb) ||
            gate.Door.Species is { } species && !QTarget.Matches(species,profile.Species)) { return false; }
        var face = world.Face(at.Face);
        var box = Box(at.Mode);
        var normal = ApproachNormal(at,gate,false);
        if (normal == Vector2.Zero || Vector2.Dot(request.End-gate.Center,normal) >= 0 ||
            Vector2.DistanceSquared(via,request.End) >= Vector2.DistanceSquared(request.Start,request.End))
        { return false; }
        float inset = -Vector2.Dot(normal,normal.X+normal.Y > 0 ? box.Low : box.High)+8;
        var desired = via+normal*Math.Max(0,inset-Vector2.Dot(via-gate.Center,normal));
        var point = Closest(face,desired,at.Mode);
        if (Vector2.DistanceSquared(point,desired) > 0.01f && face.Hull is ushort room &&
            Supported(room,at.Point,desired,at.Mode) && Supported(room,desired,via,at.Mode))
        { point = desired; }
        if (Vector2.Dot(point-gate.Center,normal) < inset-1 ||
            Vector2.DistanceSquared(point,gate.Door.Position) > 130*130 ||
            !Clear(face,at.Point,point,box) || !Clear(face,point,via,box) ||
            !Clear(face,point,gate.Door.Position,default)) { return false; }
        steps.Add(wait
            ? new(at with { Point = point },NavAction.Door,
                new NavInteraction(NavOperation.WaitForDoor,point,gate.Door.Id,gate.Door.Id))
            : new(at with { Point = point },NavAction.BreakDoor,
                new NavInteraction(NavOperation.None,point,gate.Door.Id,gate.Id)));
        return true;
    }

    private async ValueTask<NavDestructionTarget?> ExteriorTarget(Location from,Location to)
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
                if (solid.Outside && QueryGeometry.SweepBounds(solid.Points,a,b,default,out var hit))
                { enter = Math.Min(enter,hit.Start); }
            }
            if (enter <= 0 || enter >= 1 || Hit(source,from.Point,to.Point,box,out _,out _,index)) { continue; }
            var contact = Vector2.Lerp(from.Point,to.Point,enter);
            float distance = Vector2.Distance(from.Point,contact);
            if (distance <= 0) { continue; }
            var point = Vector2.Lerp(contact,from.Point,Math.Min(1,(box.High.Length()+22)/distance));
            if (Vector2.DistanceSquared(point,contact) > 120*120 || !Project(point,0,out var near) ||
                !world.Face(near.Face).Sea || !await Route(from,near,true).ConfigureAwait(false)) { continue; }
            return new(kind,null,null,contact);
        }
        return null;
    }

    private QSolid? FirstSolid(QPart part,Vector2 start,Vector2 end,out (float Start,float End) interval)
    {
        solids.Clear();
        part.Obstacles.Collect(Vector2.Min(start,end),Vector2.Max(start,end),solids);
        QSolid? first = null;
        interval = (1,1);
        foreach (int i in solids)
        {
            Check();
            var solid = part.Solids[i];
            if (solid.Outside || !Blocks(solid) ||
                !QueryGeometry.SweepBounds(solid.Points,start,end,default,out var hit,0.01f) ||
                hit.Start >= interval.Start) { continue; }
            first = solid;
            interval = hit;
        }
        return first;
    }

    // Only the current obstruction and the route to its near side are known.
    private async ValueTask<NavDestructionTarget?> IndoorTarget(Location from,Location to)
    {
        var source = world.Face(from.Face);
        var target = world.Face(to.Face);
        if (source.Hull == null || target.Hull == null || source.Sub is not ushort sub ||
            target.Sub != sub || world.ProtectedVessels.Contains(sub)) { return null; }
        int index = source.Part;
        if (index == 0) // Temporary flooded triangles are stored in world space.
        {
            index = Array.FindIndex(world.Interior,p => p.Owner == sub);
            if (index <= 0) { return null; }
        }
        var part = world.Interior[index];
        var pose = world.Poses[index];
        var a = pose.Local(from.Point);
        var b = pose.Local(to.Point);
        var box = Box(from.Mode);
        var offset = Vector2.Zero;
        var barrier = FirstSolid(part,a,b,out var hit);
        if (barrier == null && Allows(NavDestruction.Wall))
        {
            // A shoulder may clip the edge of a hole. Only widen that same structure.
            offset = Math.Abs(b.X-a.X) > Math.Abs(b.Y-a.Y)
                ? Vector2.UnitY*Math.Max(0,box.Top-1) : Vector2.UnitX*Math.Max(0,box.Right-1);
            barrier = FirstSolid(part,a+offset,b+offset,out hit);
            if (barrier == null)
            {
                offset = -offset;
                barrier = FirstSolid(part,a+offset,b+offset,out hit);
            }
            if (barrier?.Wall is not { } pierced) { return null; }
            int center = pierced.Section(Vector2.Lerp(a,b,hit.Start));
            if ((uint)center >= pierced.Intact.Length || pierced.Intact[center]) { return null; }
        }
        if (barrier == null || hit.Start <= 0 || hit.End >= 1) { return null; }
        var contact = Vector2.Lerp(a,b,hit.Start)+offset;
        int? section = null;
        Vector2 normal;
        if (barrier.Wall is { } wall && Allows(NavDestruction.Wall))
        {
            section = wall.Section(contact);
            if ((uint)section.Value >= wall.Intact.Length || !wall.Intact[section.Value]) { return null; }
            normal = new(-wall.Axis.Y,wall.Axis.X);
        }
        else if (barrier.Item is ushort id && Allows(NavDestruction.Item) && world.BreakableItems.Contains(id))
        { normal = Vector2.Normalize(b-a); }
        else { return null; }
        if (Vector2.Dot(normal,b-a) < 0) { normal = -normal; }
        var aim = pose.World(contact+normal*Math.Min(2,Vector2.Dot(normal,(b-a)*(hit.End-hit.Start))*0.5f));
        float pad = Math.Abs(normal.X)*box.Right + Math.Abs(normal.Y)*box.Top + 8;
        if (!Project(pose.World(contact-offset)-normal*pad,80,out var near) ||
            !Inside(near) || near.Mode == NavAction.Climb ||
            Vector2.Dot(near.Point-pose.World(contact),normal) >= 0) { return null; }

        // Another collider in front of the intended section still blocks the tool.
        var start = pose.Local(near.Point);
        var end = pose.Local(aim);
        if (FirstSolid(part,start,end,out var reach) != barrier ||
            barrier.Wall is { } structure && structure.Section(Vector2.Lerp(start,end,reach.Start)) != section)
        { return null; }
        if (!await Route(from,near,false).ConfigureAwait(false)) { return null; }
        return new(section.HasValue ? NavDestruction.Wall : NavDestruction.Item,
            barrier.Wall?.Id ?? barrier.Item,section,aim);

        bool Inside(Location point) => world.Face(point.Face) is { Hull: not null } face && face.Sub == sub &&
            Vector2.DistanceSquared(point.Point,aim) < 110*110;
    }
}
