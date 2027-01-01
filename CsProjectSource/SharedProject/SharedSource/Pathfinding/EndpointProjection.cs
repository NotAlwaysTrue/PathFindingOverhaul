using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    private static AgentShape Shape(PathFinder finder, float width, Submarine? host, Vector2 start, Vector2 end)
    {
        if (finder.GetNodePenalty?.Target is Steering steering && steering.controlledSub is Submarine sub)
        {
            return AgentShape.ForVessel(sub);
        }
        if (finder.GetSingleNodePenalty?.Target is IndoorsSteeringManager manager && manager.character?.AIController is AIController ai)
        { return AgentShape.ForCharacter(ai, width, planGaits: NavigationSettings.Creatures); }
        if (!finder.isCharacter)
        {
            // EventManager measures level progress from the reference entity,
            // often the centre of a player sub. Keep the point-sized footprint
            // used for the level length, but exclude its own connected hulls.
            Submarine? owner = null;
            if (NavigationWorld.Instance.Frozen && GameMain.GameSession?.EventManager?.pathFinder == finder &&
                EventManager.GetRefEntity() is { } reference && Vector2.DistanceSquared(start,reference.WorldPosition) < 1)
            { owner = reference as Submarine ?? reference.Submarine; }
            return new(0,0,0,0,false,owner);
        }
        var world = NavigationWorld.Instance;
        var crew = world.CrewShape;
        if (host != null || Hull.FindHull(start)?.Submarine != null || Hull.FindHull(end)?.Submarine != null ||
            world.OpenWaterKey(start,crew).Exterior != null || world.OpenWaterKey(end,crew).Exterior != null)
        {
            if (width <= crew.Right - crew.Left) { return crew; }
            int halfWidth = (int)Math.Ceiling(width / 2);
            return crew with { Left = -halfWidth, Right = halfWidth };
        }
        return AgentShape.Swimmer(width,width);
    }

    private static (Face? Face, Vector2 Point) Endpoint(Vector2 p, AgentShape shape, Hull? hint, QueryPolicy policy, bool first, bool visibility,
        Structure? stairs = null, SteeringPath? current = null, Submarine? preferred = null,
        Hull? workRoom = null, float reach = float.PositiveInfinity)
    {
        var h = workRoom ?? (shape.Character ? Hull.FindHull(p, hint) : null);
        var world = NavigationWorld.Instance;
        // For an AI these are candidates for the forward search, not
        // independent queries from the map's spawn points. This also lets
        // a prospective wall breach test the onward leg from its far side.
        bool requireReachability = shape.Actor == null;
        var access = h == null ? default : world.DockingAccess(shape);
        if (workRoom == null && h != null && preferred != null && h.Submarine != preferred && preferred.entityGrid?.GetEntities(p-preferred.Position) is { } nearby)
        {
            foreach (var entity in nearby)
            {
                if (entity is Hull own && !own.Removed && Submarine.RectContains(own.WorldRect,p)) { h=own; break; }
            }
        }
        if (h != null)
        {
            h = world.RoomAt(h,p);
            var here = Project(RegionKey.Room(h));
            if (!first || !shape.Crouches || shape.Actor is not
                { AIController: HumanAIController, AnimController.InWater: false } actor ||
                actor.CurrentHull != h || Vector2.DistanceSquared(actor.WorldPosition, p) > 4 ||
                here.Face != null && !here.Face.Region.Blocked(p,p,shape,NavAction.Walk))
            { return here; }

            // A sloped window can wedge the collider in a thin subdivision
            // even when a walk face exists further along the same slope.
            // Recover only the actor's actual start through an open seam.
            float width = shape.Right - shape.Left;
            foreach (var gap in h.ConnectedGaps)
            {
                if (!gap.IsHorizontal || !gap.IsRoomToRoom || gap.ConnectedWall != null || gap.ConnectedDoor != null ||
                    Math.Abs(gap.WorldPosition.X - p.X) > 2 * width + gap.Rect.Width / 2 ||
                    Math.Abs(gap.WorldPosition.Y - p.Y) > gap.Rect.Height / 2 + width / 2 ||
                    !NavigationWorld.Usable(gap, policy.GapWidth, shape)) { continue; }
                foreach (var side in gap.linkedTo)
                {
                    if (side is not Hull other || other == h || other.Submarine != h.Submarine || other.Removed ||
                        !h.linkedTo.Contains(other) && !h.linkedTo.OfType<Hull>().Any(parent => parent.linkedTo.Contains(other)))
                    { continue; }
                    // Inset away from the overhang rather than projecting onto its edge.
                    float direction = Math.Sign(other.WorldPosition.X - gap.WorldPosition.X);
                    float insetDistance = Math.Abs(gap.WorldPosition.X - p.X) > width ? width / 2 : 2 * width;
                    var inset = new Vector2(gap.WorldPosition.X + direction * insetDistance, p.Y);
                    var entry = Project(RegionKey.Room(other), inset);
                    if (entry.Face is { Mode: NavAction.Walk } face &&
                        Vector2.DistanceSquared(p, entry.Point) <= 9 * width * width &&
                        Visible(p, entry.Point, face.Region)) { return entry; }
                }
            }
            return here;
        }
        RegionKey? tried = null;
        if (preferred != null)
        {
            var local = world.OpenWaterKey(p,shape,preferred);
            if (local.IsShell)
            {
                tried = local;
                if (Project(local) is { Face: not null } projected) { return projected; }
            }
        }
        var water = world.OpenWaterKey(p,shape);
        if (water == tried) { return Project(RegionKey.Ocean(p)); }
        var bestWater = Project(water);
        // A shell projection can fail the caller's filters even without a preferred vessel.
        return water.IsShell && bestWater.Face == null ? Project(RegionKey.Ocean(p)) : bestWater;

        (Face? Face,Vector2 Point) Project(RegionKey key, Vector2? inset = null)
        {
            var region = world.Geometry(key, shape);
            if (h == null && ExteriorObstacles.SegmentBlocked(key,p,p,shape)) { return (null,default); }
            // An item on a wall or a character lying down projects onto the nearest walkable band.
            // Never snap across a wall into an unrelated room or cave.
            float Preference(Vector2 q)
            {
                // Prefer retaining the current stair or nearby route when two projections
                // are comparable. Never move the start to a later door or another room.
                float penalty = stairs != null && region.StairsAt(q - region.Offset) != stairs ? 24 * 24 : 0;
                if (current?.CurrentNode is WayPoint n && n.CurrentHull == h)
                { penalty += Math.Min(16 * 16, Vector2.DistanceSquared(q, n.WorldPosition) * 0.01f); }
                return penalty;
            }
            float range = h == null ? Math.Max(140, (shape.High - shape.Low).Length()) : Math.Max(180, h.Rect.Height);
            var crew = !first && workRoom == null && h != null && shape.Walk &&
                shape.Actor?.AIController is HumanAIController ? policy : null;
            var goal = crew == null ? null : CrewDestination.For(shape,p);
            bool Allowed(Face face,Vector2 point) =>
                (first || !shape.PetDrop || face.Mode != NavAction.Climb) &&
                access.Allows(face) &&
                !ExteriorObstacles.SegmentBlocked(key,point,point,shape) &&
                policy.Endpoint(face,point,first) && goal?.Allows(face,point,shape) != false &&
                (!visibility || Visible(p,point,region));
            // Points inside an excluded island must never snap through its wall.
            var occupied = shape.Actor == null ? region.Project(p,0.04f).Face : null;
            if (occupied?.Allows(shape) == true && (!access.Allows(occupied) ||
                requireReachability && workRoom == null && !world.Reachable(occupied,shape)))
            {
                return (null,default);
            }
            range = Math.Min(range, reach);
            var best = region.ProjectFor(shape,inset ?? p,range,Allowed,
                stairs != null || current != null ? Preference : null,crewDestination:crew);
            // Overlapping hull plates can put an outer walking band below
            // the interior deck. Prefer a close landing on the deck over
            // repeatedly descending a ladder towards the buried band.
            // In a ballast tank the lower band may already be submerged
            // while the reachable deck still sits above the waterline.
            if (!first && workRoom == null && h != null && shape.Actor?.AIController is HumanAIController &&
                best.Face is { Mode: NavAction.Walk } floor && !floor.Has(NavTag.Stairs) &&
                region.Buried(best.Point))
            {
                var landing = region.ProjectFor(shape,p,Math.Min(range,50), (face,point) =>
                    face.Mode == NavAction.Walk && point.Y > best.Point.Y && !QueryPolicy.BelowWater(region,point) &&
                    !region.Buried(point) && Allowed(face,point) && (!requireReachability || world.Reachable(face,shape)),
                    crewDestination:crew);
                if (landing.Face != null) { return landing; }
            }
            if (!requireReachability || best.Face == null || world.Reachable(best.Face,shape)) { return best; }
            return region.ProjectFor(shape,inset ?? p,range,(face,point) => Allowed(face,point) && world.Reachable(face,shape),
                stairs != null || current != null ? Preference : null);
        }
    }

    internal static bool Visible(Vector2 a, Vector2 b, Region r, FarseerPhysics.Dynamics.Body? ignore = null)
    {
        if (Vector2.DistanceSquared(a, b) < 16) { return true; }
        var offset = r.Key.Hull?.Submarine?.Position ?? Vector2.Zero;
        var start = ConvertUnits.ToSimUnits(a - offset);
        var end = ConvertUnits.ToSimUnits(b - offset);
        return Submarine.PickBody(start, end, collisionCategory: r.Key.Hull == null ? Physics.CollisionLevel : Physics.CollisionWall,
            customPredicate: f => r.Key.Hull == null ? f.Body != ignore :
                f.Body.UserData is Structure { IsPlatform: false, StairDirection: Direction.None }) == null;
    }
}
