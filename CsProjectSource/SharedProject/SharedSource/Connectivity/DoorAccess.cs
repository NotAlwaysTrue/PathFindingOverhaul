using Barotrauma;
using Barotrauma.Items.Components;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class NavigationWorld
{
    // An invisible door can mark an open seam between rooms. Bots cannot
    // operate it, so only accept it while the game considers it traversable.
    internal static bool HiddenInteriorDoor(Gap gap) =>
        gap.IsRoomToRoom && gap.ConnectedDoor?.Item.IsHidden == true;

    // HiddenInGame also occurs on open seams between the Hulls of one room.
    // It must not grant access to a hidden door, wall breach or exterior gap.
    private static bool OpenRoomSeam(Gap gap) =>
        gap.IsRoomToRoom && !gap.Removed && !gap.IsDisabled && !gap.IsHiddenByLinkedEntity && !gap.IsDiagonal &&
        gap.ConnectedDoor == null && gap.ConnectedWall == null && gap.Open >= 1 &&
        gap.linkedTo[0] is Hull { Removed: false, IsDisabled: false } a &&
        gap.linkedTo[1] is Hull { Removed: false, IsDisabled: false } b &&
        a != b && a.Submarine != null && a.Submarine == b.Submarine && gap.Submarine == a.Submarine;

    private static bool HiddenGap(Gap gap) => gap.IsHidden && !(gap.HiddenInGame && OpenRoomSeam(gap));

    internal static bool HiddenPassage(Gap gap) => HiddenGap(gap) ||
        gap.ConnectedDoor is { Item.IsHidden: true } door && (!gap.IsRoomToRoom || !door.CanBeTraversed);

    internal static bool DockingOpening(Gap gap, float size, AgentShape shape) =>
        !gap.Removed && !gap.IsDisabled && !gap.IsHidden &&
        gap.CanFitThrough(Math.Max(size,shape.RequiredOpening(gap))) &&
        (gap.ConnectedDoor != null || OpenBreach(gap));

    internal bool IsSealedByDoors(Region region, AgentShape shape, float width)
    {
        if (!frozen || region.Key.Hull is not Hull room || dockingRooms.ContainsKey(room)) { return false; }
        bool deniedDoor = false;
        foreach (var gap in room.ConnectedGaps)
        {
            if (Usable(gap,width,shape)) { return false; }
            deniedDoor |= gap.ConnectedDoor != null && Usable(gap,width,shape,ignoreDoorAccess:true);
        }
        // Adjacent hulls may share an open seam without a corresponding gap entity.
        return deniedDoor && !region.HeightVariant && !region.HasOpenSeam;
    }

    internal static bool Usable(Gap gap, float size, AgentShape shape = default, bool ignoreDoorAccess = false)
    {
        if (gap.Removed || gap.IsDisabled || HiddenPassage(gap)) { return false; }
        float required = Math.Max(size,shape.RequiredOpening(gap));
        if (!gap.CanFitThrough(required) && (!shape.Character || !gap.IsHorizontal || PlannedOpening(gap,shape).Height <= required))
        { return false; }
        if (Instance.preparing) { return true; }
        if (gap.ConnectedDoor is Door door)
        {
            if (door.Impassable) { return false; }
            if (ignoreDoorAccess || shape.Actor == null) { return true; }
            if (door.CanBeTraversed)
            {
                Instance.ClearDoorFailure(shape.Actor,door);
                return true;
            }
            return Instance.DoorAllowed(door,shape.Actor) ||
                shape.PlanStackCuts && gap.IsHorizontal && gap.IsRoomToRoom && CanCutSection(door,shape.Actor);
        }
        return OpenBreach(gap);
    }

    internal static bool OpenBreach(Gap gap)
    {
        if (gap.Open <= 0.05f) { return false; }
        if (gap.ConnectedWall is not Structure wall) { return true; }
        int section = wall.FindSectionIndex(gap.Position);
        if (section >= 0 && wall.Sections[section].gap == gap) { return wall.SectionBodyDisabled(section); }
        return wall.Sections.Any(s => s.gap == gap && s.damage >= wall.MaxHealth);
    }

    private sealed class DoorPermissions
    {
        internal readonly Dictionary<Door,(double Tick,bool Allowed)> Doors = new();
        internal readonly Dictionary<Door,double> RetryAfter = new();
        internal DoorWait? Wait;
        internal double KeepLimbsUntil;
        internal double Checked = -1;
        internal long Revision;
    }
    private readonly Dictionary<Character,DoorPermissions> doorAccess = new();
    // A closed door may be driven by arbitrary wiring. Only a failed attempt
    // at the actual opening can rule it out for this crew member.
    internal const double DoorResponseTime = 5;
    private const double DoorRetryDelay = 15;

    // Keep the original deadline when steering refreshes the path or the
    // bot backs up to reach a controller on its side of the door.
    internal sealed class DoorWait(Door door, double start)
    {
        internal readonly Door Door = door;
        internal double LastNear;
        internal double Elapsed => Timing.TotalTimeUnpaused - start;
        internal bool CheckedControls;
        internal Item? Control;
        internal bool NeedsFeet;
    }

    // The path can advance as soon as the hatch starts opening. Keep
    // the sensor triggered until the collider has time to pass through.
    internal bool NeedsHatchPhysics(Character actor)
    {
        if (!doorAccess.TryGetValue(actor,out var access)) { return false; }
        double now = Timing.TotalTimeUnpaused;
        if (access.Wait is { NeedsFeet: true } wait && now - wait.LastNear < 0.5)
        { access.KeepLimbsUntil = now + 1; }
        return now < access.KeepLimbsUntil;
    }

    internal DoorWait? WaitingAt(Character actor) =>
        doorAccess.TryGetValue(actor,out var access) ? access.Wait : null;

    internal bool WaitForDoor(Character actor, Door door, out DoorWait wait)
    {
        if (!doorAccess.TryGetValue(actor,out var access)) { doorAccess[actor] = access = new(); }
        double now = Timing.TotalTimeUnpaused;
        wait = access.Wait is { } current && current.Door == door && now - current.LastNear <= 0.5
            ? current : access.Wait = new(door,now);
        wait.LastNear = now;
        if (wait.Elapsed < DoorResponseTime) { return true; }
        access.Wait = null;
        access.RetryAfter[door] = now + DoorRetryDelay;
        access.Revision++;
        return false;
    }

    internal void StopWaiting(Character actor)
    {
        if (doorAccess.TryGetValue(actor,out var access)) { access.Wait = null; }
    }

    private void ClearDoorFailure(Character actor, Door door)
    {
        if (doorAccess.TryGetValue(actor,out var access) && access.RetryAfter.Remove(door))
        { access.Revision++; }
    }

    internal bool DoorAllowed(Door door, Character actor)
    {
        if (actor.AIController is HumanAIController)
        {
            if (!doorAccess.TryGetValue(actor,out var state) ||
                !state.RetryAfter.TryGetValue(door,out double retry)) { return true; }
            if (!door.CanBeTraversed && Timing.TotalTimeUnpaused < retry) { return false; }
            ClearDoorFailure(actor,door);
            return true;
        }
        if (!doorAccess.TryGetValue(actor,out var access)) { doorAccess[actor] = access = new(); }
        bool cached = access.Doors.TryGetValue(door,out var entry);
        if (cached && entry.Tick == Timing.TotalTime) { return entry.Allowed; }
        bool allowed = CheckDoor(door, actor);
        if (cached && allowed != entry.Allowed) { access.Revision++; }
        access.Doors[door] = (Timing.TotalTime,allowed);
        return allowed;
    }

    // Preserve the signed distance. Steering excludes the center line while path costs use its sign.
    internal static float DoorAxisOffset(Door door, Vector2 offset) => door.IsHorizontal ? offset.Y : offset.X;

    // Keep the button predicate's closure off the cache-hit path.
    internal static bool CanReachControl(bool walk,bool indoor,float water,float surface,float height) =>
        walk || !indoor || water > 0 && height < surface;

    internal static bool CheckDoor(Door door, Character actor, Vector2? approach = null)
    {
        var manager = actor.AIController switch
            {
                EnemyAIController enemy => enemy.PathSteering,
                HumanAIController human => human.PathSteering,
                _ => null
            };
        bool hasButton = false;
        bool ButtonAccessible(Controller button)
        {
            var room = button.Item.CurrentHull;
            if (!CanReachControl(actor.AnimController.CanWalk,room != null,room?.WaterVolume ?? 0,
                room?.WorldSurface ?? 0,button.Item.WorldPosition.Y)) return false;
            var offset = button.Item.WorldPosition - door.Item.WorldPosition;
            if (button.Item.IsHidden || offset.LengthSquared() > MathF.Pow(button.Item.InteractDistance + manager!.GetColliderLength(),2) ||
                !ISpatialEntity.IsTargetVisible(button.Item,door.Item)) { return false; }
            // Connectivity is bidirectional. Only a directed query supplies
            // the approach, using the same side rule as GetSingleNodePenalty.
            if (approach is Vector2 from)
            {
                var delta = from-door.Item.WorldPosition;
                if (Math.Sign(DoorAxisOffset(door, offset)) != Math.Sign(DoorAxisOffset(door, delta)) &&
                    door.Item.GetDirectlyConnectedComponent<MotionSensor>()?.TriggersOn(actor) != true) { return false; }
            }
            hasButton = true;
            return true;
        }
        bool allowed = manager?.CanAccessDoor(door,ButtonAccessible) == true;
        // Vanilla also returns true when there is no controller at all.
        // A crew route may only promise a closed door if it has a manual
        // action. Otherwise the search can still end at its near side.
        if (allowed && NavigationSettings.Crew && actor.AIController is HumanAIController && !door.CanBeTraversed)
        {
            allowed = hasButton || door.HasIntegratedButtons && (door.ToggleWhenClicked ||
                door.Item.Connections?.Any(static c => c.Name == "activate_out" && c.Recipients.Count > 0) == true);
        }
        return allowed;
    }

    internal long DoorRevision(Character? actor)
    {
        if (actor == null || !doorAccess.TryGetValue(actor,out var access)) { return 0; }
        if (access.Checked == Timing.TotalTime) { return access.Revision; }
        access.Checked = Timing.TotalTime;
        foreach (var door in access.RetryAfter.Keys)
        {
            if (door.Item.Removed || door.CanBeTraversed || Timing.TotalTimeUnpaused >= access.RetryAfter[door])
            {
                ClearDoorFailure(actor,door);
            }
        }
        foreach (var door in access.Doors.Keys)
        {
            if (door.Item.Removed) { access.Doors.Remove(door); access.Revision++; }
            else { DoorAllowed(door,actor); }
        }
        return access.Revision;
    }
}
