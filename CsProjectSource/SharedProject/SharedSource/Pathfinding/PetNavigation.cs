using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static class PetNavigation
{
    internal static bool Applies(Character? actor, Submarine? host) =>
        NavigationSettings.Creatures && host != null && actor is
        {
            AIController: EnemyAIController { PetBehavior: not null, State: AIState.Protect or AIState.Follow or AIState.Eat,
                SelectedAiTarget.Entity: { } target },
            IsAIControlled: true, SelectedBy: null, CurrentHull: { } room, AnimController: { CanWalk: true, InWater: false }
        } && room.Submarine == host && target.Submarine == host &&
        target is Character { CurrentHull: not null } or Item { CurrentHull: not null };

    // A pet that cannot interact with a ladder can still fall through an
    // open hatch. The ladder triangles describe the shaft, never an ascent.
    internal static bool AllowsDescent(Face from, Vector2 start, in Crossing crossing)
    {
        if (from.Mode != NavAction.Climb && crossing.To.Mode != NavAction.Climb) { return true; }
        if (from.Mode == NavAction.Climb && crossing.Via.Y > start.Y + 0.01f ||
            crossing.Landing.Y > crossing.Via.Y + 0.01f) { return false; }
        return crossing.Gap is null or { IsHorizontal: false, IsRoomToRoom: true, ConnectedDoor.CanBeTraversed: true };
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
