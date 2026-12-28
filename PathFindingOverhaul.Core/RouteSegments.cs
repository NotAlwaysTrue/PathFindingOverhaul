using System.Collections.Immutable;
using F = PathFindingOverhaul.NavSegmentFlags;

namespace PathFindingOverhaul;

internal static class RouteSegments
{
    internal static bool Supports(QuerySnapshot map, RouteHandle.Data data, int i, ushort id)
    {
        var n = data.Nodes[i];
        return map.TryFace(n.FaceId,out var face) && face.Ladder == id && face.Sub == n.SubmarineId &&
            face.Part == data.Anchors[i].Part && face.Hull == n.HullId &&
            (face.Tags & (NavTag.Platform | NavTag.Stairs | NavTag.Floor | NavTag.Walk)) == 0 &&
            (face.Tags & NavTag.Climb) != 0 && map.Ladders.ContainsKey(id);
    }

    internal static ImmutableArray<NavSegmentConstraint> Build(RouteHandle.Data data, QuerySnapshot map)
    {
        var profile = data.Request.Profile;
        if (profile.Type != NavQueryType.Humanoid || data.Obstacle != null ||
            data.Nodes[^1].Interaction?.Method == NavOperation.WaitForDoor) return [];
        var nodes = data.Nodes;
        var result = ImmutableArray.CreateBuilder<NavSegmentConstraint>(nodes.Length);
        ushort? selected = null;
        for (int i = 0; i < nodes.Length; i++)
        {
            var n = nodes[i];
            var flags = n.Interaction == null ? F.None : F.Interaction;
            if (n.Action is NavAction.Drop or NavAction.Ascend) flags |= F.ForcedMovement;
            if (n.Action is NavAction.Door or NavAction.BreakDoor) flags |= F.Gate;
            if (i == 0 || n.Action == NavAction.Dock || nodes[i-1].SubmarineId != n.SubmarineId ||
                nodes[i-1].Action != n.Action) flags |= F.Transition;
            if (n.Action != NavAction.Climb) selected = null;
            else
            {
                flags |= F.Ladder;
                if (n.Interaction is { Method: NavOperation.Ladder } op)
                {
                    selected = op.ObjectId;
                    flags |= F.Transition;
                }
                if (selected is not ushort id || !Supports(map,data,i,id))
                {
                    flags |= F.Transition;
                    selected = null;
                }
                else if (i == 0 || result[i-1].LadderId != id || nodes[i-1].HullId != n.HullId ||
                    Math.Abs(n.Position.Y-nodes[i-1].Position.Y) < .01f)
                    flags |= F.Transition;
            }
            result.Add(new(i,flags,selected,0,0));
        }
        foreach (var gate in data.Gates)
        {
            var entry = result[gate.Node];
            result[gate.Node] = entry with { Flags = entry.Flags | F.Gate };
        }
        // Only trim ends of a continuous, monotone run, not each triangle.
        float buffer = Math.Max(24,(profile.GroundedSize.Y > 0 ? profile.GroundedSize.Y : profile.Height)*.5f);
        for (int i = 1; i < result.Count;)
        {
            if (result[i].Flags != F.Ladder) { i++; continue; }
            float start = nodes[i-1].Position.Y;
            int direction = Math.Sign(nodes[i].Position.Y-start);
            int end = i;
            while (end+1 < nodes.Length && result[end+1].Flags == F.Ladder &&
                Math.Sign(nodes[end+1].Position.Y-nodes[end].Position.Y) == direction) end++;
            float limit = direction*(nodes[end].Position.Y-start)-buffer;
            for (; i <= end; i++)
            {
                float offset = direction*(nodes[i-1].Position.Y-start);
                float dy = direction*(nodes[i].Position.Y-nodes[i-1].Position.Y);
                float from = Math.Max(0,(buffer-offset)/dy), to = Math.Min(1,(limit-offset)/dy);
                if (from < to) result[i] = result[i] with { Flags = F.Ladder | F.PauseCandidate, PauseFrom = from, PauseTo = to };
            }
        }
        return result.MoveToImmutable();
    }
}
