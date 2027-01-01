using Barotrauma;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static class PetNavigation
{
    // Downward movement is independent of the stay-on-board policy. A
    // pursuing animal may still need a genuine exterior detour.
    internal static bool Pursuing(Character? actor, Submarine? host) =>
        NavigationSettings.Creatures && host != null && actor is
        {
            AIController: EnemyAIController { SelectedAiTarget.Entity: { } target,
                State: AIState.Aggressive or AIState.Attack },
            IsAIControlled: true, SelectedBy: null, CurrentHull: { } room,
            AnimController: FishAnimController { CanWalk: true, InWater: false }
        } && room.Submarine == host && target.Submarine == host &&
        target is Character or Item or Structure;

    internal static bool SafeDrop(Gap gap, Character actor)
    {
        if (gap is not { IsHorizontal: false, IsRoomToRoom: true, ConnectedDoor.CanBeTraversed: true } ||
            gap.linkedTo.Count != 2 || gap.linkedTo[0] is not Hull a || gap.linkedTo[1] is not Hull b ||
            a.Submarine != actor.Submarine || b.Submarine != a.Submarine) { return false; }
        int fall = Math.Abs((a.Rect.Y-a.Rect.Height) - (b.Rect.Y-b.Rect.Height));
        return ConvertUnits.ToSimUnits(fall) < actor.AnimController.ImpactTolerance * 0.5f;
    }

    // Reverse, optimistic connectivity check. The real search still checks
    // all approach positions and callbacks. null means an unknown connection
    // (e.g. a docking passage), never evidence that the target is isolated.
    internal static HashSet<Gap>? Returns(Hull target, AgentShape shape, float width)
    {
        var result = new HashSet<Gap>();
        var seen = new HashSet<Hull> { target };
        var rooms = new Queue<Hull>();
        rooms.Enqueue(target);
        while (rooms.TryDequeue(out var room))
        {
            if (NavigationWorld.Instance.IsDockingPassage(room)) { return null; }
            foreach (var gap in room.ConnectedGaps)
            {
                if (!NavigationWorld.Usable(gap,width,shape) ||
                    !NavigationWorld.Instance.HasBreachLink(room,gap,shape)) { continue; }
                if (!gap.IsRoomToRoom)
                {
                    result.Add(gap);
                    continue;
                }
                if (gap.linkedTo.Count != 2 ||
                    (gap.linkedTo[0] == room ? gap.linkedTo[1] : gap.linkedTo[0]) is not Hull other ||
                    other.Submarine != target.Submarine) { return null; }
                if (seen.Contains(other)) { continue; }
                if (!gap.IsHorizontal && gap.ConnectedDoor != null && !shape.Climb &&
                    room.WaterVolume <= 0 && other.WaterVolume <= 0 &&
                    !(shape.PetDrop && other.WorldPosition.Y > room.WorldPosition.Y && SafeDrop(gap,shape.Actor!)))
                { continue; }
                seen.Add(other);
                rooms.Enqueue(other);
            }
        }
        return result;
    }
    // A side door and a roof hatch in the same airlock are not a bypass.
    // Keep same-room alternatives if a divider could separate the landings.
    internal static bool HasReturn(HashSet<Gap> entrances, Region departure, Gap? exit, AgentShape shape)
    {
        foreach (var entry in entrances)
        {
            if (entry == exit) { continue; }
            if (exit == null || departure.Key.Hull is not Hull room || !entry.linkedTo.Contains(room) ||
                room.WaterVolume > 0 || departure.StairRuns.Count != 0) { return true; }
            var rect = room.WorldRect;
            int half = Math.Max(shape.Right,shape.GroundedHalfSize.X);
            if (rect.Width <= 2 * half) { return true; }
            Vector2 Landing(Gap gate) => new(Math.Clamp(gate.WorldPosition.X,rect.X + half,rect.Right - half),
                rect.Y - rect.Height + shape.WalkOffset);
            var a = Landing(exit);
            var b = Landing(entry);
            if (!departure.CoversWalkingSegment(a,b,actor:shape.Actor) ||
                departure.Blocked(a,b,shape,NavAction.Walk)) { return true; }
        }
        return false;
    }

    internal static bool Applies(Character? actor, Submarine? host)
    {
        if (!NavigationSettings.Creatures || host == null || actor is not
            {
                AIController: EnemyAIController { SelectedAiTarget.Entity: { } target } ai,
                IsAIControlled: true, SelectedBy: null, CurrentHull: { } room,
                AnimController: { CanWalk: true, InWater: false }
            } || room.Submarine != host || target.Submarine != host) { return false; }

        if (ai.PetBehavior != null && ai.State is AIState.Protect or AIState.Follow or AIState.Eat)
        { return target is Character { CurrentHull: not null } or Item { CurrentHull: not null }; }

        // A climbing creature still needs upright shaft clearance when it
        // switches from following its owner to pursuing an intruder.
        return actor.CanClimb && actor.AnimController is FishAnimController &&
            ai.State is AIState.Protect or AIState.Follow or AIState.Aggressive or AIState.Attack &&
            (target is Character { CurrentHull: not null } or Item { CurrentHull: not null } ||
             target is Structure && Hull.FindHull(target.WorldPosition)?.Submarine == host);
    }

    // A pet that cannot interact with a ladder can still fall through an
    // open hatch. The ladder triangles describe the shaft, never an ascent.
    internal static bool AllowsDescent(Face from, Vector2 start, in Crossing crossing, Character actor)
    {
        if (from.Mode != NavAction.Climb && crossing.To.Mode != NavAction.Climb) { return true; }
        if (from.Mode == NavAction.Climb && crossing.Via.Y > start.Y + 0.01f ||
            crossing.Landing.Y > crossing.Via.Y + 0.01f) { return false; }
        return crossing.Gap == null || SafeDrop(crossing.Gap,actor);
    }

    // Native steering treats consecutive ladder markers as a climb even
    // when the two markers belong to different ladders across a flat room.
    // Only edit private mesh views, never the boat's actual waypoints.
    internal static void PrepareLadders(SteeringPath path)
    {
        var nodes = path.Nodes;
        for (int first = 0; first < nodes.Count;)
        {
            var node = nodes[first];
            if (node.Ladders == null) { first++; continue; }
            int end = first + 1;
            while (end < nodes.Count && nodes[end].Ladders == node.Ladders) { end++; }
            bool flat = true;
            for (int i = Math.Max(0,first-1); i <= Math.Min(nodes.Count-1,end); i++)
            {
                var other = nodes[i];
                if (other.CurrentHull != node.CurrentHull || other.IsInWater || other.ConnectedGap is { IsHorizontal: false } ||
                    Math.Abs(other.Position.Y-node.Position.Y) > 2 * Region.WalkBandHalfHeight)
                { flat = false; break; }
            }
            if (flat)
            {
                for (int i = first; i < end; i++) { nodes[i].Ladders = null; }
            }
            else if (end - first > 3 && SingleHatch(nodes,first,end) is { } gate)
            {
                // Steering needs the entry, hatch and landing. An extra sample
                // between the hatch and landing can keep a pet on the ladder
                // after follow stops requesting motion. Keep all NavMesh
                // clearance checks and simplify only this straight ladder run.
                var last = nodes[end-1];
                node.linkedTo.Remove(nodes[first+1]);
                last.linkedTo.Remove(nodes[end-2]);
                gate.linkedTo.Clear();
                node.linkedTo.Add(gate);
                gate.linkedTo.Add(node);
                gate.linkedTo.Add(last);
                last.linkedTo.Insert(0,gate);
                nodes[first+1] = gate;
                nodes.RemoveRange(first+2,end-first-3);
                end = first + 3;
            }
            first = end;
        }
    }

    private static WayPoint? SingleHatch(List<WayPoint> nodes, int first, int end)
    {
        WayPoint? gate = null;
        for (int i = first; i < end; i++)
        {
            var n = nodes[i];
            // The lip is below the upper hull's floor. IsInWater alone also
            // reports true there in a completely dry room.
            if (n.Stairs != null || n.CurrentHull == null || n.CurrentHull.WaterVolume > 0 && n.IsInWater ||
                Math.Abs(n.Position.X - n.Ladders!.Item.Position.X) > Region.WalkBandHalfHeight)
            { return null; }
            if (n.ConnectedGap == null) { continue; }
            // Verified (unsmoothed) corridors mark both lips of the same gap.
            if (gate?.ConnectedGap == n.ConnectedGap) { continue; }
            if (gate != null || i == first || i == end-1 ||
                n.ConnectedGap is not { IsRoomToRoom: true, ConnectedDoor.IsHorizontal: true })
            { return null; }
            gate = n;
        }
        return gate;
    }
}
