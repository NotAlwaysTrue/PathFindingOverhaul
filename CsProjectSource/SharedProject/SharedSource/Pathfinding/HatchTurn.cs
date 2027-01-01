using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    // A long grounded capsule may stop short of a ladder against a wall.
    // Only try a turn for a direct descent between two dry, flat decks.
    // The whole rotation must fit before changing to shaft clearance.
    private static SteeringPath? HatchTurn(RoutePoint from, RoutePoint to, AgentShape shape,
        QueryPolicy policy, string reason)
    {
        if (!(shape.PetDrop || shape.PetInterior && shape.Climb) ||
            shape.Actor is not { AnimController: FishAnimController } actor ||
            shape.GroundedHalfSize.X <= shape.Right || !policy.CanTryShortcut ||
            from.Region.Key.Hull is not { WaterVolume: <= 0 } upper ||
            to.Region.Key.Hull is not { WaterVolume: <= 0 } lower || upper == lower ||
            upper.Submarine != lower.Submarine || upper.WorldPosition.Y <= lower.WorldPosition.Y ||
            from.Region.StairRuns.Count != 0 || to.Region.StairRuns.Count != 0) { return null; }
        var top = from.Region;
        var bottom = to.Region;
        foreach (var gap in upper.ConnectedGaps)
        {
            if (!gap.linkedTo.Contains(lower) || !PetNavigation.SafeDrop(gap,actor) ||
                shape.GroundedHalfSize.X * 2 <= gap.Size ||
                !NavigationWorld.Usable(gap,policy.GapWidth,shape)) { continue; }
            foreach (var ladder in top.Ladders)
            {
                float x = ladder.Item.WorldPosition.X;
                if (Math.Abs(x - gap.WorldPosition.X) + shape.Right + 1 > gap.Size / 2 ||
                    !bottom.Ladders.Contains(ladder)) { continue; }
                var lip = new Vector2(x,upper.WorldRect.Y - upper.Rect.Height + shape.WalkOffset);
                var gate = new Vector2(x,gap.WorldPosition.Y);
                var landing = new Vector2(x,lower.WorldRect.Y - lower.Rect.Height + shape.WalkOffset);
                if (top.LadderAt(top.ToLocal(lip)) != ladder || bottom.LadderAt(bottom.ToLocal(landing)) != ladder ||
                    top.LadderAt(top.ToLocal(gate)) != ladder ||
                    !top.Blocked(lip,lip,shape,NavAction.Walk) ||
                    !top.CoversWalkingSegment(from.World,lip,actor:actor) ||
                    !bottom.CoversWalkingSegment(landing,to.World,actor:actor) ||
                    bottom.Blocked(landing,to.World,shape,NavAction.Walk)) { continue; }

                int radius = Math.Max(shape.Top,shape.GroundedHalfSize.X);
                var turn = shape with { GroundedHalfSize = default, Left = -radius, Right = radius,
                    Top = radius, Bottom = -radius };
                if (bottom.Blocked(landing,landing,turn,NavAction.Climb) ||
                    top.Blocked(lip,gate,shape,NavAction.Climb) ||
                    bottom.Blocked(gate,landing,shape,NavAction.Climb)) { continue; }

                int side = Math.Sign(from.World.X - x);
                if (side == 0) { continue; }
                // Start on the approach side, with room for a complete
                // half-turn. Neither waypoint crosses an unverified floor.
                for (int dx = 1; dx <= Math.Min(radius,Math.Abs(from.World.X-x)); dx++)
                {
                    var pivot = lip + new Vector2(dx * side,0);
                    if (top.Blocked(pivot,pivot,turn,NavAction.Climb) ||
                        top.Blocked(from.World,pivot,shape,NavAction.Walk) ||
                        top.Blocked(pivot,lip,shape,NavAction.Climb)) { continue; }
                    RoutePoint a = new(top,pivot), b = new(top,lip), c = new(top,gate,gap), d = new(bottom,landing);
                    float cost = policy.Step(from,a) + policy.Step(a,b) + policy.Step(b,c) +
                        policy.Step(c,d,b) + policy.Step(d,to);
                    if (!float.IsFinite(cost)) { break; }
                    var path = new SteeringPath { Cost = cost };
                    Add(path,top,from.World);
                    Add(path,top,pivot);
                    Add(path,top,lip);
                    Add(path,top,gate);
                    path.Nodes[^1].ConnectedGap = gap;
                    Add(path,bottom,landing);
                    Add(path,bottom,to.World);
                    Routes.Add(path,new(shape,[top,bottom],[gap],$"[Hatch turn] {reason}")
                    { TravelCost = cost, TurnGap = gap });
                    return path;
                }
            }
        }
        return null;
    }
}
