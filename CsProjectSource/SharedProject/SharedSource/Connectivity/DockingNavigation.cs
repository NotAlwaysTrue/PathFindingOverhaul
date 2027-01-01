using System.Reflection;
using System.Reflection.Emit;
using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Items.Components;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class NavigationWorld
{
    private sealed record DockingPassage(Hull Room, Gap Hatch, Gap Middle, Hull Other);
    internal readonly record struct DockingExit(Hull Approach, Gap Hatch, PassageAnchor Anchor, Gap? Middle);

    private readonly Dictionary<Hull, DockingPassage> dockingPassages = new();
    internal long DockingRevision { get; private set; }

    internal void ConnectDockingPassage(DockingPort port)
    {
        if (frozen) { InvalidateOutsideGaps(); }
        if (!frozen || !port.Docked || port.DockingTarget is not { Docked: true } peer || peer.DockingTarget != port ||
            !dockingAnchors.TryGetValue(port, out var first) || !dockingAnchors.TryGetValue(peer, out var second)) { return; }
        NavMeshQuery.DockingChanged();
        if (first.Gap.linkedTo.OfType<Hull>().FirstOrDefault(h => !h.ShouldBeSaved && !h.Removed) is not Hull a ||
            second.Gap.linkedTo.OfType<Hull>().FirstOrDefault(h => !h.ShouldBeSaved && !h.Removed) is not Hull b || a == b) { return; }
        var middle = port.Item.linkedTo.Concat(peer.Item.linkedTo).OfType<Gap>()
            .FirstOrDefault(g => !g.ShouldBeSaved && !g.Removed && g.linkedTo.Contains(a) && g.linkedTo.Contains(b));
        if (middle == null || dockingPassages.ContainsKey(a) || dockingPassages.ContainsKey(b)) { return; }
        dockingPassages.Add(a, new(first.Hull, first.Gap, middle, b));
        dockingPassages.Add(b, new(second.Hull, second.Gap, middle, a));
        DockingRevision++;
    }

    internal void RemoveDockingPassage(Hull hull)
    {
        if (dockingPassages.Remove(hull, out var passage))
        {
            NavMeshQuery.DockingChanged();
            dockingPassages.Remove(passage.Other);
            DockingRevision++;
            InvalidateOutsideGaps();
        }
    }

    internal static bool LiveOpening(bool removed,bool disabled,float open) =>
        !removed && !disabled && open > 0.05f;

    private (Hull Hull, Gap Gap, Gap? Middle)? DockConnection(DockingPort port)
    {
        if (port.DockingTarget is not { } other || !dockingAnchors.TryGetValue(other, out var peer)) { return null; }
        return (peer.Hull, peer.Gap, DockingRoute.MiddleOpening(port, other));
    }

    private (Hull Hull, Gap Gap)? DockPeer(DockingPort port, AgentShape shape, float width)
    {
        if (DockConnection(port) is not { Middle: { } middle } peer || !Usable(middle, width, shape) ||
            !Usable(dockingAnchors[port].Gap, width, shape) || !Usable(peer.Gap, width, shape)) { return null; }
        return (peer.Hull, peer.Gap);
    }

    internal bool ConnectedHatches(Gap a, Gap b, AgentShape shape, float width)
    {
        foreach (var (port, anchor) in dockingAnchors)
        {
            if (anchor.Gap != a || DockConnection(port) is not { } peer || peer.Gap != b) { continue; }
            return peer.Middle is { } middle && LiveOpening(middle.Removed, middle.IsDisabled, middle.Open) &&
                Usable(middle, width, shape);
        }
        return false;
    }

    internal bool IsDockingPassage(Hull? hull) => hull != null && dockingPassages.ContainsKey(hull);

    // A character in a newly created docking hull can start on either side's baked mesh.
    // The game's temporary hulls and middle gap describe the live approach to each hatch.
    internal IEnumerable<DockingExit> DockingExits(Hull hull, AgentShape shape, float width)
    {
        if (!dockingPassages.TryGetValue(hull, out var passage)) { yield break; }
        if (Exit(hull, passage, null) is { } local) { yield return local; }
        if (Usable(passage.Middle, width, shape) && dockingPassages.TryGetValue(passage.Other, out var other) &&
            Exit(passage.Other, other, passage.Middle) is { } remote) { yield return remote; }

        DockingExit? Exit(Hull approach, DockingPassage side, Gap? middle)
        {
            if (side.Room.Removed || !Usable(side.Hatch, width, shape, ignoreDoorAccess: true)) { return null; }
            var room = Geometry(RegionKey.Room(side.Room), shape);
            foreach (var anchor in SideAnchors(room,side.Hatch,shape))
            {
                // The temporary docking hull has no baked faces. Its own
                // checked hatch and middle gap supply the actor's origins.
                if (shape.Actor != null ? anchor.Face.Allows(shape) : Reachable(anchor.Face,shape))
                { return new(approach,side.Hatch,anchor,middle); }
            }
            return null;
        }
    }
}

[HarmonyPatch(typeof(DockingPort), nameof(DockingPort.Lock))]
internal static class DockingPassageLocked
{
    static void Postfix(DockingPort __instance)
    {
        if (NavigationSettings.Core) { NavigationWorld.Instance.ConnectDockingPassage(__instance); }
    }
}

[HarmonyPatch(typeof(Hull), nameof(Hull.Remove))]
internal static class DockingPassageRemoved
{
    static void Prefix(Hull __instance) => NavigationWorld.Instance.RemoveDockingPassage(__instance);
}

// The return order normally finishes as soon as the character's coordinate frame changes.
// A swimmer straddling an exterior hatch and a temporary docking hull can
// both use the destination frame before the character reaches a room.
[HarmonyPatch]
internal static class ReturnThroughDockingPassage
{
    static IEnumerable<MethodBase> TargetMethods()
    {
        yield return AccessTools.DeclaredMethod(typeof(AIObjectiveReturn), "Act");
        yield return AccessTools.DeclaredMethod(typeof(AIObjectiveReturn), "CheckObjectiveState");
    }

    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
    {
        // Match the declaring type used by the game's call instruction.
        var submarine = AccessTools.PropertyGetter(typeof(Entity), nameof(Entity.Submarine));
        var target = AccessTools.PropertyGetter(typeof(AIObjectiveReturn), nameof(AIObjectiveReturn.Target));
        var compare = AccessTools.DeclaredMethod(typeof(ReturnThroughDockingPassage), nameof(ReturnFrame));
        var code = instructions.ToList();
        for (int i = 0; i < code.Count; i++)
        {
            var instruction = code[i];
            // Keep the real receiver for character.Submarine.IsConnectedTo(Target).
            if (i + 3 < code.Count && instruction.Calls(submarine) && code[i + 1].opcode == OpCodes.Ldarg_0 &&
                code[i + 2].Calls(target) && code[i + 3].opcode.FlowControl == FlowControl.Cond_Branch)
            {
                yield return new CodeInstruction(OpCodes.Ldarg_0).MoveLabelsFrom(instruction);
                yield return new CodeInstruction(OpCodes.Call, compare);
            }
            else { yield return instruction; }
        }
    }

    private static Submarine? ReturnFrame(Character character, AIObjectiveReturn objective) =>
        NavigationSettings.Crew && character.Submarine == objective.Target &&
            (character.CurrentHull?.Submarine != objective.Target || NavigationWorld.Instance.IsDockingPassage(character.CurrentHull))
            ? null : character.Submarine;
}

// IsAirlock also matches "airlockaccess" rooms with no exterior opening.
// Rank the actual doors on the requested vessel before accepting a friendly
// vessel's named airlock. FindSafety deliberately compares different vessels.
[HarmonyPatch(typeof(AIObjectiveReturn), "FindAirlockHull")]
internal static class ReturnEntrance
{
    private static readonly ConditionalWeakTable<AIObjectiveReturn, HashSet<Hull>> failed = new();

    // Some boats use a thin hull between the hatch and the actual room.
    // Aim through the open passage so that idle steering doesn't take over
    // with the swimmer still straddling the hatch.
    private static void AimInside(AIObjectiveGoTo move, Hull entry)
    {
        var shape = AgentShape.ForCharacter(move.character.AIController);
        if (entry.Rect.Height >= shape.Top - shape.Bottom) { return; }
        Gap? hatch = null, passage = null;
        foreach (var gap in entry.ConnectedGaps)
        {
            if (gap.IsHorizontal || !NavigationWorld.Usable(gap,0,shape)) { continue; }
            if (!gap.IsRoomToRoom && gap.ConnectedDoor is { CanBeTraversed: true })
            {
                if (hatch != null) { return; }
                hatch = gap;
            }
            else if (gap.IsRoomToRoom && gap.ConnectedDoor == null && gap.ConnectedWall == null)
            {
                if (passage != null) { return; }
                passage = gap;
            }
        }
        if (hatch == null || passage == null ||
            (hatch.Position.Y - entry.Position.Y) * (passage.Position.Y - entry.Position.Y) >= 0 ||
            passage.linkedTo.OfType<Hull>().FirstOrDefault(h => h != entry && h.Submarine == entry.Submarine) is not Hull room)
        { return; }
        var prior = move.requiredCondition;
        move.requiredCondition = () => move.character.CurrentHull != entry && (prior?.Invoke() ?? true);
        move.Target = room;
    }

    internal static HashSet<Hull>? TrackAttempts(AIObjectiveReturn objective, AIObjectiveGoTo move)
    {
        if (!NavigationSettings.Crew || objective.otherFriendlySubAirlockDistanceMultiplier.HasValue ||
            move.Target is not Hull room || room.Submarine != objective.originalTarget) { return null; }
        move.Abandoned += () => failed.GetOrCreateValue(objective).Add(room);
        AimInside(move,room);
        return failed.TryGetValue(objective, out var tried) && !tried.Contains(room) ? tried : null;
    }

    static void Postfix(AIObjectiveReturn __instance, ref Hull? __result)
    {
        if (!NavigationSettings.Crew || __instance.otherFriendlySubAirlockDistanceMultiplier.HasValue ||
            __instance.originalTarget is not { Removed: false } home ||
            __instance.character.AIController is not HumanAIController ai) { return; }

        if (__instance.failedMoveOutsideAttempts == 0) { failed.Remove(__instance); }
        failed.TryGetValue(__instance, out var tried);
        var shape = AgentShape.ForCharacter(ai);
        Hull? best = null;
        (bool Tried, bool UnmarkedClosed, float Distance, ushort Id) rank = default;
        foreach (var room in Hull.HullList)
        {
            if (room.Submarine != home || room.Removed || NavigationWorld.Instance.IsDockingPassage(room)) { continue; }
            foreach (var gap in room.ConnectedGaps)
            {
                if (gap.IsRoomToRoom || gap.ConnectedDoor == null ||
                    !NavigationWorld.Usable(gap, shape.Right - shape.Left, shape)) { continue; }
                var distance = Vector2.DistanceSquared(ai.Character.WorldPosition, gap.WorldPosition);
                // An open docking hatch can lead straight into a small,
                // unnamed vestibule. Let it compete by distance with named
                // airlocks, and try other entrances after a failed approach.
                var candidate = (tried?.Contains(room) == true,
                    !room.IsAirlock && !gap.ConnectedDoor.CanBeTraversed, distance, room.ID);
                if (best != null && candidate.CompareTo(rank) >= 0) { continue; }
                best = room;
                rank = candidate;
            }
        }
        // Keep vanilla's fallback if no usable door was found. Once all
        // entrances have failed, start a fresh pass at the preferred entrance.
        if (best == null) { return; }
        if (rank.Tried) { tried!.Clear(); }
        __result = best;
    }
}

// A shell waypoint moves with a vessel even in open water. Vanilla's
// return filter would reject that water as part of a different submarine.
[HarmonyPatch(typeof(AIObjectiveReturn), "Act")]
internal static class ReturnThroughOpenWater
{
    static void Postfix(AIObjectiveReturn __instance)
    {
        // Leave the unrestricted fallback and custom filters intact.
        if (!NavigationSettings.Crew ||
            __instance.moveOutsideObjective is not { ExtraNodeFilter: { } filter } move ||
            filter.Method.DeclaringType?.DeclaringType != typeof(AIObjectiveReturn) ||
            PatchChecks.Patched(filter.Method) || filter.GetInvocationList().Length != 1)
        { return; }

        // Changing the destination alone can still send the diver through the
        // failed door and across the interior to the other airlock.
        var tried = ReturnEntrance.TrackAttempts(__instance, move);
        move.ExtraNodeFilter = node => node.Waypoint.CurrentHull is not { } room ||
            filter(node) && !(node.Waypoint.ConnectedGap is { IsRoomToRoom: false } && tried?.Contains(room) == true);
    }
}

internal static class DockingRoute
{
    // Either side can own the temporary opening between the two docking hulls.
    internal static Gap? MiddleOpening(DockingPort port, DockingPort peer) =>
        port.Docked && peer.Docked && peer.DockingTarget == port && port.IsLocked &&
        (port.gap ?? peer.gap) is { IsRoomToRoom: true } middle ? middle : null;

    // Dock() updates the two local port maps before Lock() creates a passage.
    // A distant vessel's cached connected set can also lag a new docking link.
    internal static bool CanTraverse(Submarine source, Submarine destination, Character actor)
    {
        if (source == destination) { return true; }
        if (source.ConnectedDockingPorts.Count == 0 || actor.AIController is not HumanAIController ai) { return false; }
        var shape = AgentShape.ForCharacter(ai);
        var ports = source.ConnectedDockingPorts;
        if (ports.Count == 1 && ports.TryGetValue(destination, out var direct)) { return Passable(direct, destination); }

        List<Submarine> visited = [source];
        for (int i = 0; i < visited.Count; i++)
        {
            foreach (var (next, port) in visited[i].ConnectedDockingPorts)
            {
                if (visited.Contains(next) || !Passable(port, next)) { continue; }
                if (next == destination) { return true; }
                visited.Add(next);
            }
        }
        return false;

        // Some ports have no separate hatch. Door access stays with the path search.
        bool Passable(DockingPort port, Submarine next) =>
            !next.Removed && port.DockingTarget is { } peer && peer.Item.Submarine == next &&
            Fits(MiddleOpening(port, peer)) &&
            (port.Door == null || Fits(port.Door.LinkedGap)) &&
            (peer.Door == null || Fits(peer.Door.LinkedGap));

        bool Fits(Gap? gap) => gap is { IsRoomToRoom: true } &&
            (NavigationWorld.Usable(gap, 0, shape, ignoreDoorAccess: true) ||
             shape.Crouching() is { } low && NavigationWorld.Usable(gap, 0, low, ignoreDoorAccess: true));
    }
}
