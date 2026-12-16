using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal readonly record struct Rejection(Portal Line, ushort Id, string Reason);

internal sealed partial class MeshPreview
{
    internal static bool ShowInvalid;
    internal static IEnumerable<Rejection> Rejections()
    {
        foreach (var snapshot in primary.snapshots.Values)
        {
            if (snapshot.Region.Obsolete || snapshot.Rejected == null) { continue; }
            foreach (var entry in snapshot.Rejected)
            { yield return entry with { Line = entry.Line.Offset(snapshot.Region.Offset) }; }
        }
    }

    internal static string GapReason(Gap gap, AgentShape shape)
    {
        if (!ShowInvalid || !gap.IsRoomToRoom) { return "No link"; }
        foreach (var entity in gap.linkedTo)
        {
            if (entity is not Hull hull || !primary.snapshots.TryGetValue(RegionKey.Room(hull),out var snapshot))
            { continue; }
            var region = snapshot.Region;
            if (region.Obsolete) { continue; }
            if (!region.Openings.TryGetValue(gap,out var bands)) { continue; }
            if (bands.Length == 0) { return "No support"; }
            var clear = new List<Portal>();
            bool fits = false;
            foreach (var band in bands)
            {
                if (!NavigationWorld.ClipOpening(band.Span.Offset(region.Offset),gap,shape,out var edge)) { continue; }
                region.ClearParts(edge,shape,band.Face.Mode,clear);
                if (clear.Count != 0) { fits = true; break; }
            }
            if (!fits) { return "Clearance"; }
        }
        return "No link";
    }
}

internal sealed partial class Region
{
    // Replay the physical capture only for visible diagnostic tiles. Never
    // append to the live room's ladders, switches or cached obstacles.
    internal Rejection[] DiagnoseSupports(AgentShape shape, FaceIsland[] visible)
    {
        if (Key.Hull is not Hull h) { return []; }
        var preview = new Region(Key,shape,empty:true);
        var result = new List<Rejection>();
        var runs = new List<Portal>();
        var cuts = new List<(float Start,float End)>();
        var rect = h.Rect;
        void Mark(Portal floor, ushort id, string reason)
        {
            var line = floor.Offset(Vector2.UnitY*WalkOffset);
            if (line.B.X <= rect.Left || line.A.X >= rect.Right) { return; }
            line = Slice(line,Math.Max(line.A.X,rect.Left),Math.Min(line.B.X,rect.Right));
            if (line.Middle.Y > rect.Y || line.Middle.Y < rect.Y-rect.Height || line.B.X-line.A.X < 2) { return; }
            result.Add(new(line.Offset(bakeOffset),id,reason));
        }
        void Inspect(Portal floor, ushort id)
        {
            SupportedRuns(floor,runs,cuts,WalkOffset);
            foreach (var (lo,hi) in cuts)
            {
                var span = new Portal(Vector2.Lerp(floor.A,floor.B,lo),Vector2.Lerp(floor.A,floor.B,hi));
                if (!NearRamp(span.Middle+bakeOffset+Vector2.UnitY*(WalkOffset-WalkBandHalfHeight)))
                { Mark(span,id,"Occluded"); }
            }
            foreach (var run in runs)
            {
                var local = run.Middle+bakeOffset+Vector2.UnitY*WalkOffset;
                if (NearRamp(local)) { continue; }
                var point = ToWorld(local);
                if (Blocked(point,point,shape,NavAction.Walk))
                {
                    if (shape.Crouching() is AgentShape low)
                    {
                        var layer = NavigationWorld.Instance.Geometry(Key,low);
                        var p = point+Vector2.UnitY*(low.WalkOffset-WalkOffset);
                        if (!layer.Blocked(p,p,low,NavAction.Crouch)) { continue; }
                    }
                    Mark(run,id,"Clearance");
                }
                else if (Project(point,1).Face is { } face && !visible.Contains(face.Island))
                { Mark(run,id,"Isolated"); }
            }
        }
        preview.CaptureRoom(h,null,(line,id) => Mark(line,id,"Buried"),Inspect);
        return result.ToArray();
    }
}
